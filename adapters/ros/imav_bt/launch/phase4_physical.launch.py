import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    prefix = get_package_prefix("imav_bt")
    arg = LaunchConfiguration
    disable_raptor = ExecuteProcess(
        cmd=[os.path.join(prefix, "lib", "imav_bt", "set_external_mode.py"), arg("mavlink_url"), "--activation-source", "0", "--configure-only", "--wait", "120"],
        output="screen",
    )
    nodes = [
        Node(
            package="imav_bt", executable="bt_node.py", name="imav_bt", output="screen",
            parameters=[{"autostart": ParameterValue(arg("autostart"), value_type=bool), "flight_plan": "flight_b", "mission4_backend": "live", "mission4_tip_m": ParameterValue(arg("ring_tip_m"), value_type=float), "mission4_calibration_file": arg("calibration_file"), "use_sim_time": False}],
            remappings=[("/odometry", arg("odom_topic"))],
        ),
        Node(
            package="imav_bt", executable="px4_flight_manager.py", name="px4_flight_manager", output="screen",
            parameters=[{"takeoff_alt": ParameterValue(arg("takeoff_altitude"), value_type=float), "min_local_alt": ParameterValue(arg("handoff_altitude"), value_type=float), "cruise_speed": ParameterValue(arg("cruise_speed"), value_type=float), "local_flu": True, "hold_setpoint": True, "goal_yaw": False, "use_sim_time": False}],
        ),
        Node(
            package="imav_bt", executable="disc_detector.py", name="disc_detector", output="screen",
            parameters=[{"engine": arg("sam3_engine"), "prompts": arg("sam3_prompts"), "min_memory_mb": ParameterValue(arg("sam3_min_memory_mb"), value_type=int), "image_topic": arg("image_topic"), "camera_info_topic": arg("camera_info_topic"), "odom_topic": arg("odom_topic"), "use_sim_time": False}],
        ),
    ]
    return LaunchDescription([
        DeclareLaunchArgument("autostart", default_value="false"),
        DeclareLaunchArgument("odom_topic", default_value="/lio/odometry"),
        DeclareLaunchArgument("mavlink_url", default_value="udpin:0.0.0.0:14551"),
        DeclareLaunchArgument("takeoff_altitude", default_value="0.46"),
        DeclareLaunchArgument("handoff_altitude", default_value="0.33"),
        DeclareLaunchArgument("cruise_speed", default_value="0.25"),
        DeclareLaunchArgument("ring_tip_m", default_value="0.10"),
        DeclareLaunchArgument("image_topic", default_value="/front_camera/rect/image_rect"),
        DeclareLaunchArgument("camera_info_topic", default_value="/front_camera/rect/camera_info"),
        DeclareLaunchArgument("calibration_file", default_value=os.path.join(
            get_package_share_directory("camera_publisher"),
            "Data",
            "calibration_front_mira.yaml",
        )),
        DeclareLaunchArgument("sam3_engine", default_value=os.environ.get("IMAV_SAM3_ENGINE", "")),
        DeclareLaunchArgument("sam3_prompts", default_value="['brown circles']"),
        DeclareLaunchArgument("sam3_period_s", default_value="1.0"),
        DeclareLaunchArgument("sam3_min_memory_mb", default_value="0"),
        RegisterEventHandler(OnProcessExit(target_action=disable_raptor, on_exit=lambda event, context: nodes if event.returncode == 0 else [EmitEvent(event=Shutdown(reason="RAPTOR disable failed; Phase 4 disabled"))])),
        disable_raptor,
    ])
