import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from imav_arena.paths import gz_transport_ip

# Point the viewer's camera at the drone once PX4 has spawned it. $0 is the
# model, $1-$3 the camera offset from it. /gui/follow only exists once the
# viewer has loaded CameraTracking, so it is retried until it answers.
FOLLOW_SCRIPT = (
    'for i in $(seq 1 180); do '
    'gz model --list 2>/dev/null | grep -q "$0" && break; sleep 1; done; '
    'for i in $(seq 1 60); do '
    'gz service -s /gui/follow --reqtype gz.msgs.StringMsg '
    '--reptype gz.msgs.Boolean --timeout 2000 --req "data: \\"$0\\"" 2>/dev/null '
    '| grep -q "data: true" && break; sleep 1; done; '
    'gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d '
    '--reptype gz.msgs.Boolean --timeout 2000 --req "x: $1, y: $2, z: $3" '
    '>/dev/null 2>&1; echo "[follow] viewer camera following $0"'
)


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory("imav_arena"), "launch")

    common = {
        "world_dir": LaunchConfiguration("world_dir"),
    }
    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "gazebo.launch.py")),
        launch_arguments={
            **common,
            "gui": LaunchConfiguration("gui"),
            "model": LaunchConfiguration("model"),
            "world_file": LaunchConfiguration("world_file"),
            "see_through": LaunchConfiguration("see_through"),
        }.items(),
    )

    px4 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "px4_sitl.launch.py")),
        launch_arguments={
            **common,
            "model": LaunchConfiguration("model"),
            "spawn_pose": LaunchConfiguration("spawn_pose"),
            "airframe": LaunchConfiguration("airframe"),
            "activation_source": LaunchConfiguration("activation_source"),
            "auto_alt": LaunchConfiguration("auto_alt"),
            "local_flu": LaunchConfiguration("local_flu"),
            "base_link_offset_m": LaunchConfiguration("base_link_offset_m"),
            **sim_time,
        }.items(),
    )

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "sensors.launch.py")),
        launch_arguments={
            "model": LaunchConfiguration("model"),
            **sim_time,
        }.items(),
        condition=IfCondition(LaunchConfiguration("sensors")),
    )

    follow = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            FOLLOW_SCRIPT,
            [LaunchConfiguration("model"), "_0"],
            "-4.0",
            "0.0",
            "3.0",
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("gui"),
                    "'.lower() == 'true' and '",
                    LaunchConfiguration("follow"),
                    "'.lower() == 'true'",
                ]
            )
        ),
    )

    return LaunchDescription(
        [
            # Every process here that speaks gz-transport — the server, the
            # viewer, PX4, the clock and sensor bridges — has to advertise on
            # an address the others can actually reach. Set once, up front, so
            # they cannot disagree.
            SetEnvironmentVariable("GZ_IP", gz_transport_ip()),
            DeclareLaunchArgument("world_dir", default_value="/tmp/arena_gz"),
            DeclareLaunchArgument("gui", default_value="false"),
            DeclareLaunchArgument("model", default_value="mira"),
            DeclareLaunchArgument("base_link_offset_m", default_value="0.0"),
            DeclareLaunchArgument("world_file", default_value="arena.sdf"),
            DeclareLaunchArgument("see_through", default_value="false"),
            DeclareLaunchArgument(
                "spawn_pose", default_value="-2.25,-6.0,0.3,0,0,0"
            ),
            DeclareLaunchArgument("airframe", default_value="4001"),
            DeclareLaunchArgument("activation_source", default_value="2"),
            DeclareLaunchArgument("auto_alt", default_value="1.5"),
            DeclareLaunchArgument("local_flu", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "sensors",
                default_value="false",
                description="Bridge camera and lidar into ROS with sensor TFs.",
            ),
            DeclareLaunchArgument(
                "follow",
                default_value="true",
                description="With gui:=true, keep the viewer's camera on the drone. "
                "The mouse still works; right-click the drone for Follow/Move to.",
            ),
            gazebo,
            follow,
            TimerAction(period=25.0, actions=[px4, sensors]),
        ]
    )
