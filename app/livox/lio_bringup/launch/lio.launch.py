import os
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_SCRIPTS_DIR = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'scripts'))
sys.path.insert(0, _SCRIPTS_DIR)
from lio_config import load_runtime_config


def _default_params_path():
    runtime_root = os.environ.get('XDG_RUNTIME_DIR', tempfile.gettempdir())
    return os.path.join(runtime_root, 'lio_bringup', 'fast_lio.yaml')


def _resolve_params_path(requested_path):
    if requested_path:
        return os.path.abspath(requested_path)
    return _default_params_path()

def _static_tf_action(config, paths):
    calibration_file = os.path.join(
        paths['calib_dir'],
        f"calibration_lidar_{config['airframe_version']}.yaml")
    return Node(
        package='lio_bringup',
        executable='static_tf_broadcaster.py',
        name='calibration_static_tf_broadcaster',
        output='screen',
        arguments=[
            '--calibration-file', calibration_file,
            '--parent-frame', config['body_frame'],
            '--lidar-frame', config['lidar_frame'],
            '--imu-frame', config['imu_frame'],
            '--imu-source', config['imu_source'],
        ],
    )

def _visualization_action(config):
    return Node(
        package='lio_bringup',
        executable='odometry_visualizer',
        name='lio_odometry_visualizer',
        output='screen',
        parameters=[{'use_sim_time': bool(config['use_sim_time'])}],
    )
def _px4_imu_adapter_action(config):
    return Node(
        package='lio_bringup',
        executable='px4_imu_adapter',
        name='px4_imu_adapter',
        output='screen',
        parameters=[
            {'frame_id': config['body_frame']},
            {'use_sim_time': bool(config['use_sim_time'])},
        ],
        remappings=[
            ('~/sensor_combined_in', '/fmu/out/sensor_combined'),
            ('~/sensor_selection_in', '/fmu/out/sensor_selection'),
            ('~/sensors_status_imu_in', '/fmu/out/sensors_status_imu'),
            ('~/vehicle_imu_status_in', '/fmu/out/vehicle_imu_status'),
            ('~/timesync_status_in', '/fmu/out/timesync_status'),
            ('~/imu_out', '/lio/pixhawk_imu'),
        ],
    )


def _px4_bridge_action(config):
    return Node(
        package='localization_bridge',
        executable='lio_px4_bridge_node',
        name='lio_px4_bridge_node',
        output='screen',
        parameters=[{'use_sim_time': bool(config['use_sim_time'])}],
    )



def _fast_lio_actions(params_path, config, use_sim_time=False):
    return [Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fastlio_mapping',
        output='screen',
        parameters=[params_path, {'use_sim_time': use_sim_time}],
        remappings=[('/Odometry', config['odom_topic'])],
    )]


def _on_required_exit(event, context, label):
    '''Fails the launch on any exit of a required candidate process, including a "clean"
    exit code 0 -- a required node has no legitimate reason to exit on its own while the
    system is live. The one exception is a process dying as a consequence of shutdown
    already in progress (normal bag EOF or an external Ctrl-C), which this must not
    overwrite with a spurious failure.'''

    if context.is_shutdown:
        return []
    raise RuntimeError(
        f'{label} exited unexpectedly with exit code {event.returncode}')


def _supervise_required_action(action, label):
    return RegisterEventHandler(OnProcessExit(
        target_action=action,
        on_exit=lambda event, context: _on_required_exit(event, context, label),
    ))


def _supervised_fast_lio_actions(nodes):
    handlers = [
        _supervise_required_action(node, 'FAST-LIO node')
        for node in nodes
    ]
    return handlers + list(nodes)


def _on_config_generated(event, nodes, bag_actions):
    if event.returncode != 0:
        return [
            EmitEvent(event=Shutdown(
                reason=f'lio_config_gen failed with exit code {event.returncode}'))
        ]
    return list(nodes) + bag_actions


def _on_bag_exit(event):
    if event.returncode != 0:
        raise RuntimeError(
            f'rosbag playback failed with exit code {event.returncode}')
    return [EmitEvent(event=Shutdown(
        reason='rosbag playback completed at end of bag'))]


def _bag_command(config):
    topics = ['/livox/lidar', '/drone/pose']
    topics.append('/lio/pixhawk_imu' if config['imu_source'] == 'pixhawk'
                  else '/livox/imu')
    return [
        'ros2', 'bag', 'play', config['bag_path'],
        '--rate', str(config['playback_rate']),
        '--delay', str(config['playback_delay_sec']),
        '--start-offset', str(config['start_time_sec']),
        '--clock', '--topics', *topics,
    ]


def _bag_actions(config):
    if config['runtime_mode'] != 'bag':
        return []
    play = ExecuteProcess(cmd=_bag_command(config), output='screen')
    exit_handler = RegisterEventHandler(OnProcessExit(
        target_action=play,
        on_exit=lambda event, context: _on_bag_exit(event),
    ))
    return [exit_handler, play]




def _paths(context):
    share = get_package_share_directory('lio_bringup')
    return {
        'hw_config': os.path.join(share, 'config', 'hw_config.yaml'),
        'calib_dir': os.path.join(share, 'Data'),
    }


# Launch arguments that override a scalar hw_config key for one run. Empty
# means "use hw_config", so the tracked file never has to be edited to sweep
# the evaluation matrix.
_OVERRIDE_ARGS = ('bag_name', 'imu_source', 'playback_rate')


def _launch_overrides(context):
    overrides = {}
    for name in _OVERRIDE_ARGS:
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = value
    return overrides


def _requested_bag_path(context):
    value = LaunchConfiguration('bag_path').perform(context)
    if not value:
        return None
    path = os.path.abspath(value)
    if not os.path.isfile(os.path.join(path, 'metadata.yaml')):
        raise RuntimeError(f'bag metadata does not exist: {path}')
    return path




def _config_gen_command(paths, overrides):
    cmd = ['ros2', 'run', 'lio_bringup', 'lio_config_gen.py',
           '--hw-config', paths['hw_config'],
           '--calib-dir', paths['calib_dir'],
           '--out', paths['out']]
    for key, value in overrides.items():
        cmd.extend(['--override', f'{key}={value}'])
    return cmd


def _read_launch_config(hw_config_path, overrides=None, require_bag_present=True):
    return load_runtime_config(
        hw_config_path, require_bag_present=require_bag_present, overrides=overrides)


def _setup(context, *args, **kwargs):
    p = _paths(context)
    overrides = _launch_overrides(context)
    requested_bag_path = _requested_bag_path(context)
    if requested_bag_path is not None:
        overrides.update({
            'lio_preset': 'bag_preset',
            'lid_topic': '/livox/lidar',
        })
    config = _read_launch_config(
        p['hw_config'], overrides, require_bag_present=requested_bag_path is None)
    if requested_bag_path is not None:
        config['bag_path'] = requested_bag_path
    requested_params = LaunchConfiguration('params_file').perform(context)
    p['out'] = _resolve_params_path(requested_params)
    actions = []

    bag_actions = _bag_actions(config)
    nodes = _fast_lio_actions(
        p['out'], config, use_sim_time=bool(config['use_sim_time']))
    static_tf_node = _static_tf_action(config, p)
    visualization_node = _visualization_action(config)
    px4_imu_adapter_node = _px4_imu_adapter_action(config)
    px4_bridge_node = _px4_bridge_action(config)
    supervised_nodes = [
        _supervise_required_action(static_tf_node, 'Static TF broadcaster'),
        _supervise_required_action(
            visualization_node, 'Odometry visualizer'),
        _supervise_required_action(
            px4_imu_adapter_node, 'PX4 IMU adapter'),
        _supervise_required_action(px4_bridge_node, 'LIO PX4 bridge'),
        static_tf_node,
        visualization_node,
        px4_imu_adapter_node,
        px4_bridge_node,
    ]
    supervised_nodes.extend(_supervised_fast_lio_actions(nodes))

    regenerate = LaunchConfiguration('regenerate_config').perform(context)
    if regenerate.lower() in ('true', '1'):
        os.makedirs(os.path.dirname(p['out']), exist_ok=True)
        generate = ExecuteProcess(
            cmd=_config_gen_command(p, overrides),
            output='screen',
        )
        # Register before starting the short-lived generator so its exit cannot
        # race handler registration. Only a zero exit code starts consumers.
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=generate,
            on_exit=lambda event, context: _on_config_generated(
                event, supervised_nodes, bag_actions),
        )))
        actions.append(generate)
    else:
        if not os.path.isfile(p['out']):
            raise RuntimeError(
                f'regenerate_config is false but parameter file is missing: {p["out"]}')
        actions.extend(supervised_nodes)
        actions.extend(bag_actions)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='Optional writable parameter path. Empty selects the '
                        'FAST-LIO2 runtime parameter path.'),
        DeclareLaunchArgument(
            'regenerate_config', default_value='true',
            description='Regenerate the estimator parameter file from FileStorage configs first.'),
        *[DeclareLaunchArgument(
            name, default_value='',
            description=f'Override hw_config {name} for this run. '
                        'Empty uses the value in hw_config.yaml.')
          for name in _OVERRIDE_ARGS],
        DeclareLaunchArgument(
            'bag_path', default_value='',
            description='Absolute rosbag2 directory for a native Livox CustomMsg replay.'),
        OpaqueFunction(function=_setup),
    ])
