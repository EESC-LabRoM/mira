import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from imav_bt.speeds import SPEEDS


def generate_launch_description():
    arena = os.path.join(get_package_share_directory("imav_arena"), "launch")
    here = os.path.join(get_package_share_directory("imav_bt"), "launch")
    detector = os.path.join(
        get_package_share_directory("hotspot_detector"), "launch"
    )
    odom = "/odometry"
    stage_only = LaunchConfiguration("stage_only")
    handoff = LaunchConfiguration("handoff_altitude")
    external_mode = LaunchConfiguration("external_mode")
    bt = Node(
        package="imav_bt",
        executable="bt_node.py",
        name="imav_bt",
        output="screen",
        parameters=[
            {
                "autostart": ParameterValue(
                    LaunchConfiguration("autostart"), value_type=bool
                ),
                "arena_file": PathJoinSubstitution(
                    [
                        get_package_share_directory("imav_bt"),
                        "config",
                        [LaunchConfiguration("course"), ".yaml"],
                    ]
                ),
                "mission1_maneuver_backend": "traj_gen",
                "mission3_maneuver_backend": "px4",
                "mission3_payload_backend": "stub",
                "mission1_stage_only": ParameterValue(stage_only, value_type=bool),
                "mission2_fake": ParameterValue(
                    LaunchConfiguration("fake_mission2"), value_type=bool
                ),
                "disabled_missions": ParameterValue(
                    PythonExpression(
                        ["'", LaunchConfiguration("skip"), "'.split(',')"]
                    ),
                    value_type=List[str],
                ),
                "use_sim_time": True,
            }
        ],
        remappings=[("/odometry", odom)],
    )
    flight = [
        Node(
            package="imav_bt",
            executable="odometry_converter.py",
            name="vehicle_odom_converter",
            output="screen",
            parameters=[
                {
                    "local_flu": False,
                    "world_frame": "odom",
                    "odom_topic": odom,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="imav_bt",
            executable="pos_cmd_to_raptor.py",
            name="pos_cmd_to_raptor",
            output="screen",
            parameters=[
                {
                    "local_flu": False,
                    "out_topic": "/fmu/in/trajectory_setpoint",
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="baby_counter",
            executable="baby_counter_node.py",
            name="baby_counter",
            output="screen",
            parameters=[
                PathJoinSubstitution(
                    [
                        FindPackageShare("baby_counter"),
                        "config",
                        "baby_counter.yaml",
                    ]
                ),
                {
                    "backend": LaunchConfiguration("count_backend"),
                    "engine": LaunchConfiguration("count_engine"),
                    "use_sim_time": True,
                },
            ],
            condition=IfCondition(LaunchConfiguration("count_dolls")),
        ),
        Node(
            package="imav_bt",
            executable="px4_flight_manager.py",
            name="px4_flight_manager",
            output="screen",
            parameters=[
                {
                    "takeoff_alt": ParameterValue(
                        LaunchConfiguration("takeoff_altitude"), value_type=float
                    ),
                    "min_local_alt": ParameterValue(handoff, value_type=float),
                    "cruise_speed": 0.8,
                    "hold_setpoint": False,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="imav_bt",
            executable="arena_markers.py",
            name="arena_markers",
            output="screen",
            parameters=[
                {
                    "world_file": [LaunchConfiguration("course"), ".sdf"],
                    "config": PathJoinSubstitution(
                        [
                            get_package_share_directory("imav_bt"),
                            "config",
                            [LaunchConfiguration("course"), ".yaml"],
                        ]
                    ),
                    "use_sim_time": True,
                }
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(here, "mission1_traj_gen.launch.py")
            ),
            launch_arguments={
                **{name: LaunchConfiguration(name) for name in SPEEDS},
                "gate_source": LaunchConfiguration("gate_source"),
                "stage_distance": LaunchConfiguration("stage_distance"),
                "survey": PathJoinSubstitution(
                    [
                        get_package_share_directory("imav_bt"),
                        "config",
                        [LaunchConfiguration("course"), ".yaml"],
                    ]
                ),
                "odom_topic": odom,
                "local_survey": "false",
                "use_sim_time": "true",
            }.items(),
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
                "use_sim_time": "true",
            }.items(),
        ),
    ]
    external = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "imav_bt",
            "set_external_mode.py",
            LaunchConfiguration("mavlink_url"),
            "--wait",
            "120",
        ],
        output="screen",
        condition=IfCondition(external_mode),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Arm and start Flight A after launch.",
            ),
            DeclareLaunchArgument(
                "stage_only",
                default_value="false",
                description="Land after centering before win_1.",
            ),
            DeclareLaunchArgument(
                "skip",
                default_value="",
                description="Missions to skip, comma separated: skip:=mission2.",
            ),
            DeclareLaunchArgument(
                "gate_source",
                default_value="gt",
                description="Comma-separated gate sources: gt, lidar, window.",
            ),
            DeclareLaunchArgument(
                "course",
                default_value="arena",
                description="Gazebo world and trajectory survey: arena or hangar.",
            ),
            DeclareLaunchArgument(
                "stage_distance",
                default_value="1.0",
                description="Distance before a gate used for staging [m].",
            ),
            DeclareLaunchArgument(
                "takeoff_altitude",
                default_value="1.5",
                description="PX4 takeoff height [m].",
            ),
            DeclareLaunchArgument(
                "handoff_altitude",
                default_value="1.0",
                description="Minimum local altitude accepted after takeoff [m].",
            ),
            DeclareLaunchArgument(
                "gui", default_value="true", description="Open the Gazebo viewer."
            ),
            DeclareLaunchArgument(
                "follow",
                default_value="true",
                description="With the GUI open, keep its camera on the drone.",
            ),
            DeclareLaunchArgument(
                "sensors",
                default_value="true",
                description="Bridge camera and lidar into ROS with sensor TFs.",
            ),
            DeclareLaunchArgument(
                "mavlink_url",
                default_value="udpin:0.0.0.0:14550",
                description="MAVLink endpoint used to configure external mode.",
            ),
            DeclareLaunchArgument(
                "external_mode",
                default_value="false",
                description="Configure PX4 external mode before starting the tree.",
            ),
            DeclareLaunchArgument(
                "sam3_engine",
                default_value=os.environ.get("IMAV_SAM3_ENGINE", ""),
                description="TensorRT engine, or a .safetensors/.pt reference "
                "checkpoint, that answers the crate prompt in Phase 3.",
            ),
            DeclareLaunchArgument("sam3_warmup_runs", default_value="2"),
            DeclareLaunchArgument(
                "sam3_min_memory_mb",
                default_value="0",
                description="Minimum free memory after SAM3 warm-up [MiB].",
            ),
            DeclareLaunchArgument(
                "fake_mission2",
                default_value="false",
                description="Mission 2 stops in front of the window and lands, "
                "without entering the room.",
            ),
            DeclareLaunchArgument(
                "count_backend",
                default_value="transformers",
                description="Counting model: transformers (SAM 3 with the "
                "tracker), muggled (SAM 3.1), tensorrt (Embedl INT8 SAM 3).",
            ),
            DeclareLaunchArgument(
                "count_engine",
                default_value="",
                description="Checkpoint the muggled backend loads, the "
                "sam3.1_multiplex.pt path.",
            ),
            DeclareLaunchArgument(
                "count_dolls",
                default_value="false",
                description="Run the Transformers SAM 3 doll counter for Mission 2.",
            ),
            DeclareLaunchArgument(
                "see_through",
                default_value="false",
                description="Make the dark room translucent to watch Mission 2. "
                "Debug aid: the down camera sees through it too.",
            ),
            *[
                DeclareLaunchArgument(name, default_value=default, description=description)
                for name, (default, description) in SPEEDS.items()
            ],
            RegisterEventHandler(
                OnProcessExit(
                    target_action=external,
                    on_exit=lambda event, context: (
                        [bt]
                        if event.returncode == 0
                        else [
                            EmitEvent(
                                event=Shutdown(
                                    reason="EXTERNAL setup failed; Mission 1 disabled"
                                )
                            )
                        ]
                    ),
                ),
                condition=IfCondition(external_mode),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(arena, "arena.launch.py")),
                launch_arguments={
                    "gui": LaunchConfiguration("gui"),
                    "follow": LaunchConfiguration("follow"),
                    "sensors": LaunchConfiguration("sensors"),
                    "world_file": [LaunchConfiguration("course"), ".sdf"],
                    "see_through": LaunchConfiguration("see_through"),
                    "activation_source": "0",
                    "auto_alt": handoff,
                    "local_flu": "false",
                    "use_sim_time": "true",
                }.items(),
            ),
            TimerAction(period=30.0, actions=flight),
            TimerAction(
                period=45.0,
                actions=[
                    external,
                    GroupAction(actions=[bt], condition=UnlessCondition(external_mode)),
                ],
            ),
        ]
    )
