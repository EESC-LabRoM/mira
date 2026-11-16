import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arena = os.path.join(get_package_share_directory("imav_arena"), "launch")
    detector = os.path.join(
        get_package_share_directory("hotspot_detector"), "launch"
    )

    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    odom = LaunchConfiguration("odom_topic")
    local_flu = ParameterValue(LaunchConfiguration("local_flu"), value_type=bool)
    altitude = LaunchConfiguration("altitude")

    bt = Node(
        package="imav_bt",
        executable="bt_node.py",
        name="imav_bt",
        output="screen",
        parameters=[
            {
                "autostart": ParameterValue(
                    LaunchConfiguration("bt_autostart"), value_type=bool
                ),
                "mission3_maneuver_backend": "px4",
                "mission3_payload_backend": "stub",
                "precision_landing": False,
                "disabled_missions": ["mission1", "mission2", "mission4"],
                **sim_time,
            }
        ],
        remappings=[("/odometry", odom)],
    )
    nodes = [
        Node(
            package="imav_bt",
            executable="odometry_converter.py",
            name="vehicle_odom_converter",
            output="screen",
            parameters=[
                {
                    "local_flu": local_flu,
                    "world_frame": LaunchConfiguration("odom_frame"),
                    "odom_topic": odom,
                    **sim_time,
                }
            ],
        ),
        Node(
            package="imav_bt",
            executable="px4_flight_manager.py",
            name="px4_flight_manager",
            output="screen",
            parameters=[
                {
                    "takeoff_alt": ParameterValue(altitude, value_type=float),
                    "min_local_alt": ParameterValue(
                        LaunchConfiguration("handoff_altitude"), value_type=float
                    ),
                    "cruise_speed": ParameterValue(
                        LaunchConfiguration("cruise_speed"), value_type=float
                    ),
                    "local_flu": local_flu,
                    "hold_setpoint": True,
                    **sim_time,
                }
            ],
        ),
        Node(
            package="imav_bt",
            executable="arena_markers.py",
            name="arena_markers",
            output="screen",
            parameters=[
                {"world_file": LaunchConfiguration("world_file"), **sim_time}
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(detector, "hotspot_detector.launch.py")
            ),
            launch_arguments={
                "odom_topic": odom,
                "image_topic": "/down_camera/image",
                "camera_info_topic": "/down_camera/camera_info",
                "sam3_engine": LaunchConfiguration("sam3_engine"),
                "sam3_warmup_runs": LaunchConfiguration("sam3_warmup_runs"),
                "sam3_min_memory_mb": LaunchConfiguration("sam3_min_memory_mb"),
                **sim_time,
            }.items(),
        ),
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument("bt_autostart", default_value="true"),
            DeclareLaunchArgument("altitude", default_value="1.5"),
            DeclareLaunchArgument("handoff_altitude", default_value="1.0"),
            DeclareLaunchArgument("cruise_speed", default_value="0.8"),
            DeclareLaunchArgument("activation_source", default_value="0"),
            DeclareLaunchArgument("odom_topic", default_value="/odometry"),
            DeclareLaunchArgument("odom_frame", default_value="odom"),
            DeclareLaunchArgument("local_flu", default_value="false"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument(
                "sam3_engine",
                default_value=os.environ.get("IMAV_SAM3_ENGINE", ""),
                description="TensorRT engine, or a .safetensors/.pt reference "
                "checkpoint, that answers the box prompt. Empty blocks takeoff.",
            ),
            DeclareLaunchArgument("sam3_warmup_runs", default_value="2"),
            DeclareLaunchArgument(
                "sam3_min_memory_mb",
                default_value="0",
                description="Minimum free memory after SAM3 warm-up [MiB].",
            ),
            DeclareLaunchArgument(
                "world_file",
                default_value="mission3_bench.sdf",
                description="The bench: arena.sdf's light and box positions "
                "with every other mission's obstacle removed, and a hot_patch "
                "standing in for the thermal signature, as the red box does "
                "on the vehicle. arena.sdf is the full course.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(arena, "arena.launch.py")
                ),
                launch_arguments={
                    "gui": LaunchConfiguration("gui"),
                    "sensors": "true",
                    "activation_source": LaunchConfiguration("activation_source"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "world_file": LaunchConfiguration("world_file"),
                    "auto_alt": LaunchConfiguration("handoff_altitude"),
                    "local_flu": LaunchConfiguration("local_flu"),
                }.items(),
            ),
            TimerAction(period=30.0, actions=nodes),
            TimerAction(period=45.0, actions=[bt]),
        ]
    )
