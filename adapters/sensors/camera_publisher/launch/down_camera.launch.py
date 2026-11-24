import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    UnsetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    calibration = os.path.join(
        get_package_share_directory('mira_description'),
        'calibration', 'calibration_down_mira.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'sensor_id', default_value='0',
            description='nvarguscamerasrc sensor-id for the CSI down camera.'),
        DeclareLaunchArgument('fps', default_value='30.0'),
        DeclareLaunchArgument('invert_image', default_value='false'),
        # Argus builds its FrameConsumer on EGL, and an X display it cannot
        # authenticate against -- an ssh -X session's DISPLAY -- fails it with
        # "BadParameter ... Failed to create FrameConsumer" and no frames. An
        # empty DISPLAY is not enough; it has to be absent. Scoped, so the rest
        # of the launch keeps whatever display it was given.
        GroupAction([
            UnsetEnvironmentVariable('DISPLAY'),
            UnsetEnvironmentVariable('XAUTHORITY'),
            Node(
                package='camera_publisher',
                executable='camera_node',
                namespace='down_camera',
                name='down_camera',
                output='screen',
                parameters=[{
                    'device': ['csi://', LaunchConfiguration('sensor_id')],
                    'backend': 'gstreamer',
                    'camera_name': 'down_camera',
                    'frame_id': 'down_camera_optical_frame',
                    'camera_info_url': f'file://{calibration}',
                    'width': 1640,
                    'height': 1232,
                    'fps': LaunchConfiguration('fps'),
                    # Meaningless for the gstreamer backend (the Argus pipeline
                    # always converts to BGR internally); kept only to satisfy
                    # CameraNode's generic 4-character pixel_format parameter.
                    'pixel_format': 'BGR3',
                    'invert_image': LaunchConfiguration('invert_image'),
                }],
            ),
        ]),
        Node(
            package='camera_publisher',
            executable='static_tf_broadcaster.py',
            name='down_camera_static_tf',
            output='screen',
            arguments=[
                '--calibration-file', calibration,
                '--camera-name', 'down_camera',
            ],
        ),
    ])