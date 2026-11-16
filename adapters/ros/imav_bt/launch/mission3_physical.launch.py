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
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    detector = os.path.join(
        get_package_share_directory("hotspot_detector"), "launch"
    )
    autostart = LaunchConfiguration("autostart")
    odom = LaunchConfiguration("odom_topic")
    altitude = LaunchConfiguration("altitude")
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
                "arena_file": os.path.join(
                    get_package_share_directory("imav_bt"), "config", "hangar.yaml"
                ),
                "local_anchors": True,
                "mission3_maneuver_backend": "px4",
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
                description="Arm and start Mission 3 after launch.",
            ),
            DeclareLaunchArgument(
                "skip",
                default_value="mission1,mission2",
                description="Missions to skip, comma separated. Phase 3 alone "
                "by default: this launch brings up no traj_gen.",
            ),
            DeclareLaunchArgument(
                "odom_topic",
                default_value="/lio/odometry",
                description="Estimator output. LIO publishes this directly; "
                "nothing round-trips through PX4 on the vehicle.",
            ),
            DeclareLaunchArgument(
                "altitude",
                default_value="1.5",
                description="Takeoff height [m], flown by PX4 before the tree "
                "sends its first goal.",
            ),
            DeclareLaunchArgument(
                "handoff_altitude",
                default_value="1.45",
                description="Minimum local altitude accepted after OFFBOARD takeoff.",
            ),
            DeclareLaunchArgument(
                "cruise_speed",
                default_value="0.4",
                description="How fast the setpoint walks toward a goal [m/s]. "
                "The drone never jumps to a goal; it is flown there at this speed.",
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
                "pair, whose K is the projection matrix and whose D is zero. "
                "Without these the detector cannot turn a pixel into a point "
                "on the floor.",
            ),
            DeclareLaunchArgument(
                "calibration_file",
                default_value=os.path.join(
                    get_package_share_directory("camera_publisher"),
                    "Data",
                    "calibration_down_mira.yaml",
                ),
                description="As-built down camera mount, the same file the "
                "static TF is broadcast from. airframe.yaml is SITL only.",
            ),
            DeclareLaunchArgument(
                "sam3_engine",
                default_value=os.environ.get("IMAV_SAM3_ENGINE", ""),
                description="TensorRT engine that answers the box prompt, or a "
                ".safetensors/.pt reference checkpoint off-Jetson. Empty blocks "
                "takeoff. Build one with model/build_engine.py.",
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
                "and the strip just stays dark.",
            ),
            DeclareLaunchArgument(
                "servo_pin",
                default_value="32",
                description="Physical J12 pin driving Mission 3's one servo, the "
                "cone release. It is wired to pin 32 (pwmchip3).",
            ),
            DeclareLaunchArgument(
                "drop_cone_us",
                default_value="1000",
                description="Pulse the servo drives to when the cone is dropped.",
            ),
            DeclareLaunchArgument(
                "servo_min_us",
                default_value="1000",
                description="Lower travel limit. Phase 4 flies 1100 until the "
                "linkage is trusted.",
            ),
            DeclareLaunchArgument(
                "servo_max_us",
                default_value="2000",
                description="Upper travel limit.",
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
                "mavlink_url",
                default_value="udpin:0.0.0.0:14551",
                description="MAVLink endpoint used to disable automatic RAPTOR "
                "activation. A MAVProxy --out, not the serial device: the "
                "shell it drives is exclusive and the GCS needs its own stream.",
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
                                    reason="RAPTOR disable failed; Mission 3 disabled"
                                )
                            )
                        ]
                    ),
                ),
            ),
            disable_raptor,
            # The only setpoint producer on the vehicle: it takes off, flies the
            # tree's goals at cruise_speed and holds. hold_setpoint stays True,
            # unlike Mission 1, where traj_gen takes the stream over after takeoff.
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
                        "cruise_speed": ParameterValue(
                            LaunchConfiguration("cruise_speed"), value_type=float
                        ),
                        "local_flu": True,
                        "hold_setpoint": True,
                        "use_sim_time": False,
                    }
                ],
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
            # Starts with the payload, the way thermal_cam starts its own TF.
            Node(
                package="imav_bt",
                executable="payload_static_tf.py",
                name="payload_static_tf",
                output="screen",
                arguments=[
                    "--calibration-file",
                    os.path.join(
                        get_package_share_directory("imav_bt"),
                        "Data",
                        "calibration_payload_mira.yaml",
                    ),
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
                    "sam3_engine": LaunchConfiguration("sam3_engine"),
                    "sam3_warmup_runs": LaunchConfiguration("sam3_warmup_runs"),
                    "sam3_min_memory_mb": LaunchConfiguration("sam3_min_memory_mb"),
                    "thermal_topic": LaunchConfiguration("thermal_topic"),
                    "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                    "calibration_file": LaunchConfiguration("calibration_file"),
                    "odom_topic": odom,
                    "use_sim_time": "false",
                }.items(),
            ),
        ]
    )
