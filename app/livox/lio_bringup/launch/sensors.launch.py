import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Livox Mid-360 driver parameters. Mirrors
# livox_ros_driver2/launch_ROS2/msg_MID360_launch.py, except frame_id, which
# this launch drives from the `lidar_frame` argument.
_LIVOX_XFER_FORMAT = 1     # 0 PointCloud2(PointXYZRTL), 1 Livox CustomMsg
_LIVOX_MULTI_TOPIC = 0     # all LiDARs share one topic
_LIVOX_DATA_SRC = 0        # 0 live LiDAR
_LIVOX_OUTPUT_TYPE = 0
_LIVOX_LVX_PATH = '/home/livox/livox_test.lvx'  # unused for data_src=0


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def _camera_actions(context):
    actions = []
    if _is_true(context, 'camera'):
        front_camera_launch = os.path.join(
            get_package_share_directory('camera_publisher'),
            'launch', 'front_camera.launch.py')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(front_camera_launch)))
    if _is_true(context, 'down_camera'):
        down_camera_launch = os.path.join(
            get_package_share_directory('camera_publisher'),
            'launch', 'down_camera.launch.py')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(down_camera_launch)))
    return actions


def _lidar_actions(context):
    if not _is_true(context, 'lidar'):
        return []

    parent_frame = LaunchConfiguration('parent_frame').perform(context)
    lidar_frame = LaunchConfiguration('lidar_frame').perform(context)
    imu_frame = LaunchConfiguration('imu_frame').perform(context)
    imu_source = LaunchConfiguration('imu_source').perform(context)
    airframe_version = LaunchConfiguration('airframe_version').perform(context)

    livox_config = LaunchConfiguration('livox_config').perform(context)
    if not livox_config:
        livox_config = os.path.join(
            get_package_share_directory('livox_ros_driver2'),
            'config', 'MID360_config.json')
    if not os.path.isfile(livox_config):
        raise RuntimeError(f'Livox config not found: {livox_config}')

    calibration = os.path.join(
        get_package_share_directory('lio_bringup'),
        'Data', f'calibration_lidar_{airframe_version}.yaml')
    if not os.path.isfile(calibration):
        raise RuntimeError(f'calibration file not found: {calibration}')

    driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[{
            'xfer_format': _LIVOX_XFER_FORMAT,
            'multi_topic': _LIVOX_MULTI_TOPIC,
            'data_src': _LIVOX_DATA_SRC,
            'publish_freq': float(
                LaunchConfiguration('publish_freq').perform(context)),
            'output_data_type': _LIVOX_OUTPUT_TYPE,
            'frame_id': lidar_frame,
            'lvx_file_path': _LIVOX_LVX_PATH,
            'user_config_path': livox_config,
            'cmdline_input_bd_code': LaunchConfiguration('bd_code').perform(context),
        }],
    )

    static_tf = Node(
        package='lio_bringup',
        executable='static_tf_broadcaster.py',
        name='calibration_static_tf_broadcaster',
        output='screen',
        arguments=[
            '--calibration-file', calibration,
            '--parent-frame', parent_frame,
            '--lidar-frame', lidar_frame,
            '--imu-frame', imu_frame,
            '--imu-source', imu_source,
        ],
    )
    return [driver, static_tf]


def _setup(context, *args, **kwargs):
    return _camera_actions(context) + _lidar_actions(context)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera', default_value='true',
            description='Bring up the front camera and its TF chain.'),
        DeclareLaunchArgument(
            'down_camera', default_value='true',
            description='Bring up the CSI down camera and its TF chain.'),
        DeclareLaunchArgument(
            'lidar', default_value='true',
            description='Bring up the Livox Mid-360 driver and the LiDAR/IMU TF.'),
        DeclareLaunchArgument(
            'airframe_version', default_value='mira',
            description='Selects lio_bringup/Data/calibration_lidar_<airframe_version>.yaml '
                        'for the LiDAR/IMU extrinsics.'),
        DeclareLaunchArgument('parent_frame', default_value='base_link'),
        DeclareLaunchArgument(
            'lidar_frame', default_value='lidar_link',
            description='Frame the Livox cloud is stamped in and the TF child frame.'),
        DeclareLaunchArgument('imu_frame', default_value='imu_link'),
        DeclareLaunchArgument(
            'imu_source', default_value='pixhawk', choices=['pixhawk', 'livox'],
            description='Selects which base_link->imu edge the static TF publishes '
                        '(matches hw_config.yaml imu_source).'),
        DeclareLaunchArgument('publish_freq', default_value='10.0'),
        DeclareLaunchArgument('bd_code', default_value='livox0000000001'),
        DeclareLaunchArgument(
            'livox_config', default_value='',
            description='Override path to the Livox JSON config. Empty uses '
                        'livox_ros_driver2/config/MID360_config.json.'),
        OpaqueFunction(function=_setup),
    ])
