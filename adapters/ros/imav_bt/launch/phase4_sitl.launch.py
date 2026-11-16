import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arena = os.path.join(get_package_share_directory("imav_arena"), "launch", "arena.launch.py")
    arg = LaunchConfiguration
    bt = Node(
        package="imav_bt", executable="bt_node.py", name="imav_bt", output="screen",
        parameters=[{"autostart": ParameterValue(arg("autostart"), value_type=bool), "flight_plan": "flight_b", "mission4_backend": "live", "mission4_tip_m": ParameterValue(arg("ring_tip_m"), value_type=float), "use_sim_time": True}],
    )
    flight = [
        Node(
            package="imav_bt", executable="odometry_converter.py", name="vehicle_odom_converter", output="screen",
            parameters=[{"local_flu": False, "world_frame": "odom", "odom_topic": "/odometry", "use_sim_time": True}],
        ),
        Node(
            package="imav_bt", executable="px4_flight_manager.py", name="px4_flight_manager", output="screen",
            parameters=[{"takeoff_alt": ParameterValue(arg("takeoff_altitude"), value_type=float), "min_local_alt": ParameterValue(arg("handoff_altitude"), value_type=float), "cruise_speed": ParameterValue(arg("cruise_speed"), value_type=float), "local_flu": False, "hold_setpoint": True, "goal_yaw": True, "use_sim_time": True}],
        ),
    ]
    detector = Node(
        package="imav_bt", executable="disc_detector.py", name="disc_detector", output="screen",
        parameters=[{"engine": arg("sam3_engine"), "prompts": arg("sam3_prompts"), "min_memory_mb": ParameterValue(arg("sam3_min_memory_mb"), value_type=int), "use_sim_time": True}],
    )
    return LaunchDescription([
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("follow", default_value="true"),
        DeclareLaunchArgument("takeoff_altitude", default_value="0.93"),
        DeclareLaunchArgument("handoff_altitude", default_value="0.8"),
        DeclareLaunchArgument("cruise_speed", default_value="0.25"),
        DeclareLaunchArgument("ring_tip_m", default_value="0.10"),
        DeclareLaunchArgument("sam3_engine", default_value=os.environ.get("IMAV_SAM3_ENGINE", "")),
        DeclareLaunchArgument("sam3_prompts", default_value="['brown circles', 'copper disc']"),
        DeclareLaunchArgument("sam3_min_memory_mb", default_value="0"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(arena),
            launch_arguments={"gui": arg("gui"), "follow": arg("follow"), "sensors": "true", "world_file": "phase4.sdf", "spawn_pose": "0,0,0.3,0,0,0", "activation_source": "0", "auto_alt": arg("handoff_altitude"), "local_flu": "false", "use_sim_time": "true"}.items(),
        ),
        TimerAction(period=30.0, actions=flight),
        TimerAction(period=45.0, actions=[detector]),
        TimerAction(period=60.0, actions=[bt]),
    ])
