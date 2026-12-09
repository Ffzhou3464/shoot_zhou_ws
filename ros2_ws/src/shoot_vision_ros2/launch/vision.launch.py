from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("clue_service", default_value="true"),
        DeclareLaunchArgument("target_detection", default_value="true"),
        DeclareLaunchArgument("illumination_preprocess", default_value="true"),
        DeclareLaunchArgument("simulation_mode", default_value="false"),
        DeclareLaunchArgument("target_processing_rate", default_value="5.0"),
        DeclareLaunchArgument("target_camera_info_topic", default_value="/camera/camera_info"),
        DeclareLaunchArgument("target_tag_size", default_value="0.07"),
        Node(
            package="shoot_vision_ros2",
            executable="clue_detection_node.py",
            name="shoot_clue_detection",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                "illumination_preprocess": ParameterValue(
                    LaunchConfiguration("illumination_preprocess"), value_type=bool
                ),
            }],
            condition=IfCondition(LaunchConfiguration("clue_service")),
        ),
        Node(
            package="shoot_vision_ros2",
            executable="target_detector_node.py",
            name="shoot_target_detector",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                "illumination_preprocess": ParameterValue(
                    LaunchConfiguration("illumination_preprocess"), value_type=bool
                ),
                "simulation_mode": ParameterValue(
                    LaunchConfiguration("simulation_mode"), value_type=bool
                ),
                "processing_rate": ParameterValue(
                    LaunchConfiguration("target_processing_rate"), value_type=float
                ),
                "camera_info_topic": LaunchConfiguration("target_camera_info_topic"),
                "tag_size": ParameterValue(
                    LaunchConfiguration("target_tag_size"), value_type=float
                ),
            }],
            condition=IfCondition(LaunchConfiguration("target_detection")),
        ),
    ])
