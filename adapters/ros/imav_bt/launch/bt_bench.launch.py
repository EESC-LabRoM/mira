# BENCK ONLY CODE (FOR SMOKE TESTS), NOT USEFUL FOR HUMAN OPERATORS.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    planner_mode = LaunchConfiguration("planner_mode")
    flight_plan = LaunchConfiguration("flight_plan")
    autostart = LaunchConfiguration("autostart")
    battery_drain = LaunchConfiguration("battery_drain_per_min")
    odom_stops_after = LaunchConfiguration("odom_stops_after_s")
    speed = LaunchConfiguration("speed_mps")
    payload_fail = LaunchConfiguration("payload_fail")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "planner_mode",
                default_value="normal",
                description="Fake planner mode.",
            ),
            DeclareLaunchArgument(
                "flight_plan",
                default_value="flight_a",
                description="Flight plan name.",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Arm tree at startup.",
            ),
            DeclareLaunchArgument(
                "battery_drain_per_min",
                default_value="0.0",
                description="Battery drain rate.",
            ),
            DeclareLaunchArgument(
                "odom_stops_after_s",
                default_value="0.0",
                description="Odometry timeout injection.",
            ),
            DeclareLaunchArgument(
                "speed_mps",
                default_value="1.5",
                description="Speed in m/s.",
            ),
            DeclareLaunchArgument(
                "payload_fail",
                default_value="",
                description="Payloads to force fail.",
            ),
            Node(
                package="imav_bt",
                executable="mock_arena.py",
                name="mock_arena",
                output="screen",
                parameters=[
                    {
                        "planner_mode": planner_mode,
                        "speed_mps": ParameterValue(speed, value_type=float),
                        "battery_drain_per_min": ParameterValue(
                            battery_drain, value_type=float
                        ),
                        "odom_stops_after_s": ParameterValue(
                            odom_stops_after, value_type=float
                        ),
                    }
                ],
            ),
            Node(
                package="imav_bt",
                executable="payload_node.py",
                name="payload_node",
                output="screen",
                parameters=[
                    {
                        "backend": "mock",
                        "fail": ParameterValue(payload_fail, value_type=str),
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
                        "backend": "mock",
                        "fail": ParameterValue(payload_fail, value_type=str),
                    }
                ],
            ),
            Node(
                package="imav_bt",
                executable="bt_node.py",
                name="imav_bt",
                output="screen",
                parameters=[
                    {
                        "flight_plan": flight_plan,
                        "autostart": ParameterValue(autostart, value_type=bool),
                        "mission1_maneuver_backend": "stub",
                    }
                ],
            ),
        ]
    )
