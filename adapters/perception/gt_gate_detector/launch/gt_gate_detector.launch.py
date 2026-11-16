import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    survey = LaunchConfiguration("survey")
    params = LaunchConfiguration("params")
    return LaunchDescription(
        [
            DeclareLaunchArgument("survey"),
            DeclareLaunchArgument(
                "params",
                default_value=os.path.join(
                    get_package_share_directory("gt_gate_detector"),
                    "config",
                    "detector.yaml",
                ),
            ),
            Node(
                package="gt_gate_detector",
                executable="gt_gate_detector_node.py",
                name="gt_gate_detector",
                output="screen",
                parameters=[params, {"survey": survey}],
            ),
        ]
    )
