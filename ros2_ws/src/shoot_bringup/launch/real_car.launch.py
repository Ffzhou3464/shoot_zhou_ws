from pathlib import Path
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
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
    def build_navigation(context, *args, **kwargs):
        if LaunchConfiguration("use_navigation").perform(context).lower() != "true":
            return []
        if LaunchConfiguration("use_slam").perform(context).lower() == "true":
            slam_share = Path(get_package_share_directory("slam_toolbox"))
            slam_launch = slam_share / "launch" / "online_async_launch.py"
            if not slam_launch.is_file():
                raise RuntimeError("slam_toolbox online_async_launch.py is missing")
            return [IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(slam_launch)),
                launch_arguments={
                    "slam_params_file": str(bringup_share / "config" / "slam_toolbox.yaml"),
                    "use_sim_time": "false",
                    "autostart": "true",
                    "use_lifecycle_manager": "false",
                }.items(),
            )]
        params_file = str(bringup_share / "config" / "nav2_params_real.yaml")
        map_path = LaunchConfiguration("map").perform(context).strip()
        if Path(map_path).name == "field_map.yaml":
            params_data = yaml.safe_load(Path(params_file).read_text(encoding="utf-8"))
            amcl_pose = (
                params_data.setdefault("amcl", {})
                .setdefault("ros__parameters", {})
                .setdefault("initial_pose", {})
            )
            amcl_pose["x"] = 0.0
            amcl_pose["y"] = 0.0
            amcl_pose["z"] = 0.0
            amcl_pose["yaw"] = 0.0
            with tempfile.NamedTemporaryFile(
                mode="w",
                prefix="nav2_params_field_",
                suffix=".yaml",
                delete=False,
                encoding="utf-8",
            ) as rewritten:
                yaml.safe_dump(params_data, rewritten, sort_keys=False)
                params_file = rewritten.name
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_share / "launch" / "bringup_launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "params_file": params_file,
                "use_sim_time": "false",
                "slam": "False",
                "autostart": "true",
                "use_composition": "False",
            }.items(),
        )]

    navigation = OpaqueFunction(function=build_navigation)
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(vision_share / "launch" / "vision.launch.py")),
        launch_arguments={
            "use_sim_time": "false",
            "clue_service": "true",
            "target_detection": "true",
            "calibrate_camera_info": "false",
            "simulation_mode": "false",
            "target_processing_rate": LaunchConfiguration("target_processing_rate"),
            "target_tag_size": LaunchConfiguration("target_tag_size"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_vision")),
    )

    def build_lidar(context, *args, **kwargs):
        if LaunchConfiguration("use_lidar").perform(context).lower() != "true":
            return []
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(driver_share / "launch" / "rplidar_ros2_template.launch.py")
                ),
                launch_arguments={
                    "serial_port": LaunchConfiguration("serial_port"),
                    "serial_baudrate": LaunchConfiguration("serial_baudrate"),
                    "scan_mode": LaunchConfiguration("scan_mode"),
                    "scan_frequency": LaunchConfiguration("scan_frequency"),
                    "frame_id": LaunchConfiguration("lidar_frame"),
                    "scan_topic": "/scan_raw",
                }.items(),
            ),
            Node(
                package="shoot_bringup",
                executable="scan_box_filter.py",
                name="scan_box_filter",
                output="screen",
                parameters=[{
                    "use_sim_time": False,
                    "input_topic": "/scan_raw",
                    "output_topic": "/scan",
                    # scan_box_filter clips in raw laser_link, mounted 180 deg yawed on real car.
                    "min_x": -0.245,
                    "max_x": 0.29,
                    "min_y": -0.285,
                    "max_y": 0.252,
                    "min_cluster_size": 5,
                    # Narrow rear-center wire strip so global max_x does not clip starting-zone back wall.
                    "extra_min_x": 0.28,
                    "extra_max_x": 0.49,
                    "extra_min_y": -0.065,
                    "extra_max_y": 0.045,
                }],
            ),
        ]

    lidar = OpaqueFunction(function=build_lidar)
    camera_calibration_path = (
        vision_share / "config" / "camera_calibration.yaml"
    ).resolve()
    camera_calibration_url = "file://" + str(camera_calibration_path)
    def build_camera(context, *args, **kwargs):
        if LaunchConfiguration("use_camera").perform(context).lower() != "true":
            return []
        backend = LaunchConfiguration("camera_backend").perform(context).strip().lower()
        fps_text = LaunchConfiguration("camera_fps").perform(context).strip()
        fps = int(fps_text) if fps_text else 30
        if backend == "orbbec":
            orbbec_share = Path(get_package_share_directory("orbbec_camera"))
            launch_name = LaunchConfiguration("orbbec_launch_file").perform(context).strip() or "gemini2.launch.py"
            orbbec_launch = orbbec_share / "launch" / launch_name
            if not orbbec_launch.is_file():
                raise RuntimeError(f"orbbec_camera launch file not found: {orbbec_launch}")
            return [GroupAction([
                SetRemap(src="/camera/color/image_raw", dst="/camera/image_raw"),
                SetRemap(src="/camera/color/camera_info", dst="/camera/camera_info"),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(orbbec_launch)),
                    launch_arguments={
                        "camera_name": "camera",
                        "enable_color": "true",
                        "enable_depth": "false",
                        "enable_ir": "false",
                        "enable_point_cloud": "false",
                        "enable_colored_point_cloud": "false",
                        "depth_registration": "false",
                        "publish_tf": "false",
                        "color_width": "640",
                        "color_height": "480",
                        "color_fps": str(max(5, fps)),
                    }.items(),
                ),
            ])]
        if backend == "opencv_uvc":
            pixel_format = (
                LaunchConfiguration("camera_pixel_format").perform(context).strip().upper()
                or "MJPG"
            )
            return [Node(
                package="shoot_vision_ros2",
                executable="opencv_uvc_camera_node.py",
                name="opencv_uvc_camera",
                output="screen",
                parameters=[{
                    "video_device": LaunchConfiguration("video_device").perform(context),
                    "pixel_format": pixel_format,
                    "width": 640,
                    "height": 480,
                    "fps": fps if fps > 0 else 60,
                    "camera_info_file": str(camera_calibration_path),
                }],
            )]
        params = {
            "video_device": LaunchConfiguration("video_device").perform(context),
            "image_size": [640, 480],
            "camera_name": "usb_cam",
            "camera_info_url": camera_calibration_url,
        }
        pixel_format = LaunchConfiguration("camera_pixel_format").perform(context).strip()
        if pixel_format:
            params["pixel_format"] = pixel_format
        if fps > 0:
            effective_fps = min(fps, 30) if pixel_format.upper() == "YUYV" else fps
            params["time_per_frame"] = [1, effective_fps]
        return [Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="v4l2_camera",
            output="screen",
            parameters=[params],
            remappings=[
                ("image_raw", "/camera/image_raw"),
                ("camera_info", "/camera/camera_info"),
            ],
        )]

    camera = OpaqueFunction(function=build_camera)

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
        DeclareLaunchArgument("serial_baudrate", default_value="1000000"),
        DeclareLaunchArgument("scan_mode", default_value="DenseBoost"),
        DeclareLaunchArgument("scan_frequency", default_value="10.0"),
        DeclareLaunchArgument("lidar_frame", default_value="laser_link"),
        DeclareLaunchArgument("use_camera", default_value="true"),
        DeclareLaunchArgument("video_device", default_value="/dev/video0"),
        DeclareLaunchArgument("camera_backend", default_value="opencv_uvc"),
        DeclareLaunchArgument("orbbec_launch_file", default_value="gemini2.launch.py"),
        DeclareLaunchArgument("camera_pixel_format", default_value="MJPG"),
        DeclareLaunchArgument("camera_fps", default_value="60"),
        DeclareLaunchArgument("use_slam", default_value="false"),
        DeclareLaunchArgument("target_processing_rate", default_value="50.0"),
        DeclareLaunchArgument("target_tag_size", default_value="0.07"),
        hardware_launch,
        lidar,
        camera,
        navigation,
        vision,
    ])
