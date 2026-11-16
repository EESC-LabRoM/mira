import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params",
                default_value=os.path.join(
                    get_package_share_directory("hotspot_detector"),
                    "config",
                    "detector.yaml",
                ),
                description="Colour window, score threshold and lid size.",
            ),
            DeclareLaunchArgument(
                "image_topic", default_value="/down_camera/rect/image_rect"
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/down_camera/rect/camera_info",
            ),
            DeclareLaunchArgument(
                "calibration_file",
                default_value=os.path.join(
                    get_package_share_directory("camera_publisher"),
                    "Data",
                    "calibration_down_mira.yaml",
                ),
                description="Mount the pose estimate is projected from. The "
                "thermal array's file is thermal_cam/Data/"
                "calibration_thermal_mira.yaml, same format and key.",
            ),
            DeclareLaunchArgument(
                "thermal_topic",
                default_value="/thermal/image",
                description="MLX90640 frame in degC, 32FC1, as published by "
                "thermal_cam. Not image_viz: that one is clipped to a fixed "
                "scale whose white point sits on the source temperature.",
            ),
            DeclareLaunchArgument(
                "thermal_calibration_file",
                default_value=os.path.join(
                    get_package_share_directory("thermal_cam"),
                    "Data",
                    "calibration_thermal_mira.yaml",
                ),
                description="As-built array mount, the same file thermal_cam "
                "broadcasts its static TF from.",
            ),
            DeclareLaunchArgument("odom_topic", default_value="/odometry"),
            DeclareLaunchArgument("hotspot_topic", default_value="/hotspot/detection"),
            DeclareLaunchArgument("sam3_engine", default_value=os.environ.get("IMAV_SAM3_ENGINE", "")),
            DeclareLaunchArgument("sam3_warmup_runs", default_value="2"),
            DeclareLaunchArgument("sam3_min_memory_mb", default_value="0"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(
                package="hotspot_detector",
                executable="hotspot_detector_node.py",
                name="hotspot_detector",
                output="screen",
                parameters=[
                    LaunchConfiguration("params"),
                    {
                        "image_topic": LaunchConfiguration("image_topic"),
                        "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                        "thermal_topic": LaunchConfiguration("thermal_topic"),
                        "thermal_calibration_file": LaunchConfiguration(
                            "thermal_calibration_file"
                        ),
                        "odom_topic": LaunchConfiguration("odom_topic"),
                        "calibration_file": LaunchConfiguration("calibration_file"),
                        "hotspot_topic": LaunchConfiguration("hotspot_topic"),
                        "sam3_engine": LaunchConfiguration("sam3_engine"),
                        "warmup_runs": ParameterValue(
                            LaunchConfiguration("sam3_warmup_runs"), value_type=int
                        ),
                        "min_memory_mb": ParameterValue(
                            LaunchConfiguration("sam3_min_memory_mb"), value_type=int
                        ),
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                    },
                ],
            ),
        ]
    )
