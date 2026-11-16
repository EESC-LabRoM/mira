import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from thermal_cam.config import calibration_path, default_config_path, load_config


def _setup(context, *args, **kwargs):
    config_file = LaunchConfiguration('config_file').perform(context)
    config_file = os.path.abspath(config_file) if config_file else default_config_path()
    # Load here too so a bad config fails the launch instead of one node.
    config = load_config(config_file)
    calibration = calibration_path(config)
    if not os.path.isfile(calibration):
        raise RuntimeError(f'calibration file not found: {calibration}')

    return [
        Node(
            package='thermal_cam',
            executable='thermal_cam_node.py',
            name='thermal_cam',
            output='screen',
            arguments=['--config-file', config_file],
        ),
        Node(
            package='thermal_cam',
            executable='static_tf_broadcaster.py',
            name='thermal_cam_static_tf',
            output='screen',
            arguments=[
                '--calibration-file', calibration,
                '--camera-name', config['camera_name'],
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value='',
            description='Path to thermal_config.yaml. Empty uses '
                        'thermal_cam/config/thermal_config.yaml.'),
        OpaqueFunction(function=_setup),
    ])
