import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    calibration = os.path.join(
        get_package_share_directory('mira_description'),
        'calibration', 'calibration_front_mira.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'device',
            default_value='/dev/v4l/by-id/'
            'usb-XHT-240312-J_2K_Camera_01.00.00-video-index0'),
        DeclareLaunchArgument('fps', default_value='30.0'),
        DeclareLaunchArgument('pixel_format', default_value='MJPG'),
        DeclareLaunchArgument('invert_image', default_value='false'),
        Node(
            package='camera_publisher',
            executable='camera_node',
            namespace='front_camera',
            name='front_camera',
            output='screen',
            parameters=[{
                'device': LaunchConfiguration('device'),
                'camera_name': 'front_camera',
                'frame_id': 'front_camera_optical_frame',
                'camera_info_url': f'file://{calibration}',
                'width': 640,
                'height': 480,
                'fps': LaunchConfiguration('fps'),
                'pixel_format': LaunchConfiguration('pixel_format'),
                'invert_image': LaunchConfiguration('invert_image'),
            }],
        ),
        Node(
            package='camera_publisher',
            executable='static_tf_broadcaster.py',
            name='front_camera_static_tf',
            output='screen',
            arguments=['--calibration-file', calibration],
        ),
    ])
