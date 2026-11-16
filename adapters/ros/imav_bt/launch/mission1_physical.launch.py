import os
from typing import List

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from imav_bt.speeds import SPEEDS


def generate_launch_description():
    bt_share = get_package_share_directory("imav_bt")
    baby_share = get_package_share_directory("baby_counter")
    detector = os.path.join(
        get_package_share_directory("hotspot_detector"), "launch"
    )
    survey = os.path.join(bt_share, "config", "arena.yaml")
    autostart = LaunchConfiguration("autostart")
    stage_only = LaunchConfiguration("stage_only")
    odom = LaunchConfiguration("odom_topic")
    altitude = LaunchConfiguration("takeoff_altitude")
    disable_raptor = ExecuteProcess(
        cmd=[
            os.path.join(
                get_package_prefix("imav_bt"),
                "lib",
                "imav_bt",
                "set_external_mode.py",
            ),
            LaunchConfiguration("mavlink_url"),
            "--activation-source",
            "0",
            "--configure-only",
            "--wait",
            "120",
        ],
        output="screen",
    )
    bt = Node(
        package="imav_bt",
        executable="bt_node.py",
        name="imav_bt",
        output="screen",
        parameters=[
            {
                "autostart": ParameterValue(autostart, value_type=bool),
                "arena_file": survey,
                "local_anchors": True,
                "mission1_maneuver_backend": "traj_gen",
                "mission3_maneuver_backend": "px4",
                "mission1_stage_only": ParameterValue(
                    stage_only, value_type=bool
                ),
                "mission2_fake": ParameterValue(
                    LaunchConfiguration("fake_mission2"), value_type=bool
                ),
                "precision_landing": ParameterValue(
                    LaunchConfiguration("precision_landing"), value_type=bool
                ),
                "disabled_missions": ParameterValue(
                    PythonExpression(
                        ["'", LaunchConfiguration("skip"), "'.split(',')"]
                    ),
                    value_type=List[str],
                ),
                "use_sim_time": False,
            }
        ],
        remappings=[("/odometry", odom)],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "autostart",
                default_value="false",
                description="Arm and start Mission 1 after launch.",
            ),
            DeclareLaunchArgument(
                "stage_only",
                default_value="false",
                description="Land after centering before win_1 without flying the circuit.",
            ),
            DeclareLaunchArgument(
                "skip",
                default_value="",
                description="Missions to skip, comma separated: skip:=mission2.",
            ),
            DeclareLaunchArgument(
                "fake_mission2",
                default_value="false",
                description="Mission 2 stops in front of the window and lands, "
                "without entering the room.",
            ),
            DeclareLaunchArgument(
                "precision_landing",
                default_value="true",
                description="Fly the landing approach and pad check before landing.",
            ),
            DeclareLaunchArgument(
                "count_dolls",
                default_value="true",
                description="Run the doll counter for Mission 2.",
            ),
            DeclareLaunchArgument(
                "count_backend",
                default_value="tensorrt",
                description="Counting model: tensorrt (Embedl INT8 SAM 3), "
                "transformers (SAM 3 with the tracker), muggled (SAM 3.1).",
            ),
            DeclareLaunchArgument(
                "sam3_engine",
                default_value=os.environ.get("IMAV_SAM3_ENGINE", ""),
                description="TensorRT engine that answers the crate prompt, or "
                "a .safetensors/.pt reference checkpoint off-Jetson. Empty "
                "blocks takeoff when Phase 3 is enabled.",
            ),
            DeclareLaunchArgument(
                "count_engine",
                default_value=LaunchConfiguration("sam3_engine"),
                description="Checkpoint the counter loads: the sam3_engine by "
                "default, the sam3.1_multiplex.pt path for muggled.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/down_camera/rect/image_rect",
                description="Down camera feed the hot box is found in, as "
                "published by lio_bringup sensors.launch.py. The rectified "
                "stream, not image_raw: the detector runs a plain pinhole ray "
                "to the floor with no undistortion, and the lens carries "
                "k1=0.18, k2=-0.44.",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/down_camera/rect/camera_info",
                description="Intrinsics that match image_topic -- the rectified "
                "pair, whose K is the projection matrix and whose D is zero.",
            ),
            DeclareLaunchArgument(
                "thermal_topic",
                default_value="/thermal/image",
                description="MLX90640 frame in degC that picks the hot crate. "
                "The array is narrower than the down camera, so a crate is "
                "read when the tree hovers over it, not from survey height.",
            ),
            DeclareLaunchArgument("sam3_warmup_runs", default_value="2"),
            DeclareLaunchArgument(
                "sam3_min_memory_mb",
                default_value="0",
                description="Minimum free memory after SAM3 warm-up [MiB].",
            ),
            DeclareLaunchArgument(
                "led_spi_bus",
                default_value="1",
                description="SPI bus the WS2812 DATA line is on (/dev/spidevN.0). "
                "Bus 0 also exists on this Jetson, so a wrong bus opens cleanly "
                "and the strip just stays dark. One strip, shared by Mission 3's "
                "hotspot blink and Mission 2's room light.",
            ),
            DeclareLaunchArgument(
                "led_count",
                default_value="30",
                description="LEDs on the WS2812 strip (DATA on SPI0 MOSI).",
            ),
            DeclareLaunchArgument(
                "led_blink_count",
                default_value="5",
                description="Blinks per call, 0.6 s each. 5 fills the tree's "
                "3 s hover over the hot box (missions.yaml blink_s).",
            ),
            DeclareLaunchArgument(
                "servo_pin",
                default_value="32",
                description="Physical J12 pin driving the cone release.",
            ),
            DeclareLaunchArgument(
                "drop_cone_us",
                default_value="1000",
                description="Pulse that opens the gripper over the hot box.",
            ),
            DeclareLaunchArgument("servo_min_us", default_value="1000"),
            DeclareLaunchArgument("servo_max_us", default_value="2000"),
            DeclareLaunchArgument(
                "gate_source",
                default_value="none",
                description="none: surveyed trajectory only. lidar: correct bars.",
            ),
            *[
                DeclareLaunchArgument(name, default_value=default)
                for name, (default, _) in SPEEDS.items()
            ],
            DeclareLaunchArgument("stage_distance", default_value="1.0"),
            DeclareLaunchArgument(
                "odom_topic",
                default_value="/lio/odometry",
                description="Estimator output. LIO publishes this directly; "
                "nothing round-trips through PX4 on the vehicle.",
            ),
            DeclareLaunchArgument(
                "takeoff_altitude",
                default_value="1.5",
                description="Takeoff height [m], flown by PX4 before handover.",
            ),
            DeclareLaunchArgument(
                "mavlink_url",
                default_value="udpin:0.0.0.0:14551",
                description="MAVLink endpoint used to disable automatic RAPTOR "
                "activation. A MAVProxy --out, not the serial device: the "
                "shell it drives is exclusive and the GCS needs its own stream.",
            ),
            DeclareLaunchArgument(
                "handoff_altitude",
                default_value="1.45",
                description="Minimum local altitude accepted after OFFBOARD takeoff.",
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=disable_raptor,
                    on_exit=lambda event, context: (
                        [bt]
                        if event.returncode == 0
                        else [
                            EmitEvent(
                                event=Shutdown(
                                    reason="RAPTOR disable failed; Mission 1 disabled"
                                )
                            )
                        ]
                    ),
                ),
            ),
            disable_raptor,
            Node(
                package="imav_bt",
                executable="pos_cmd_to_raptor.py",
                name="pos_cmd_to_raptor",
                output="screen",
                parameters=[
                    {
                        "local_flu": True,
                        "out_topic": "/fmu/in/trajectory_setpoint",
                        "use_sim_time": False,
                    }
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bt_share, "launch", "mission1_traj_gen.launch.py")
                ),
                launch_arguments={
                    **{name: LaunchConfiguration(name) for name in SPEEDS},
                    "stage_distance": LaunchConfiguration("stage_distance"),
                    "gate_source": LaunchConfiguration("gate_source"),
                    "survey": survey,
                    "odom_topic": odom,
                    "local_survey": "true",
                    "use_sim_time": "false",
                }.items(),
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
                            LaunchConfiguration("handoff_altitude"),
                            value_type=float,
                        ),
                        # LIO odom is local FLU, same as pos_cmd_to_raptor above;
                        # the default ENU swap sends Mission 3's goals sideways.
                        "local_flu": True,
                        "hold_setpoint": False,
                        "use_sim_time": False,
                    }
                ],
            ),
            Node(
                package="baby_counter",
                executable="baby_counter_node.py",
                name="baby_counter",
                output="screen",
                parameters=[
                    os.path.join(baby_share, "config", "baby_counter.yaml"),
                    {
                        "backend": LaunchConfiguration("count_backend"),
                        "engine": LaunchConfiguration("count_engine"),
                        "tokens": os.path.join(
                            baby_share, "config", "prompt_tokens.json"
                        ),
                        "image_topic": LaunchConfiguration("image_topic"),
                        "use_sim_time": False,
                    },
                ],
                condition=IfCondition(LaunchConfiguration("count_dolls")),
            ),
            Node(
                package="imav_bt",
                executable="led_strip_node.py",
                name="led_strip_node",
                output="screen",
                parameters=[
                    {
                        "backend": "jetson_gpio",
                        "led_spi_bus": ParameterValue(
                            LaunchConfiguration("led_spi_bus"), value_type=int
                        ),
                        "led_count": ParameterValue(
                            LaunchConfiguration("led_count"), value_type=int
                        ),
                        "led_blink_count": ParameterValue(
                            LaunchConfiguration("led_blink_count"), value_type=int
                        ),
                        "use_sim_time": False,
                    }
                ],
            ),
            # No PWM until /payload/drop_cone: the unpowered servo mechanically
            # holds the cone, and the drop drives it once to drop_cone_us.
            Node(
                package="imav_bt",
                executable="payload_node.py",
                name="payload_node",
                output="screen",
                parameters=[
                    {
                        "backend": "jetson_gpio",
                        "servo_pin": ParameterValue(
                            LaunchConfiguration("servo_pin"), value_type=int
                        ),
                        "drop_cone_us": ParameterValue(
                            LaunchConfiguration("drop_cone_us"), value_type=int
                        ),
                        "servo_min_us": ParameterValue(
                            LaunchConfiguration("servo_min_us"), value_type=int
                        ),
                        "servo_max_us": ParameterValue(
                            LaunchConfiguration("servo_max_us"), value_type=int
                        ),
                        "use_sim_time": False,
                    }
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("thermal_cam"),
                        "launch",
                        "thermal_cam.launch.py",
                    )
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(detector, "hotspot_detector.launch.py")
                ),
                launch_arguments={
                    "image_topic": LaunchConfiguration("image_topic"),
                    "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                    "sam3_engine": LaunchConfiguration("sam3_engine"),
                    "sam3_warmup_runs": LaunchConfiguration("sam3_warmup_runs"),
                    "sam3_min_memory_mb": LaunchConfiguration("sam3_min_memory_mb"),
                    "thermal_topic": LaunchConfiguration("thermal_topic"),
                    "odom_topic": odom,
                    "use_sim_time": "false",
                }.items(),
            ),
        ]
    )
