import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from imav_bt.speeds import SPEEDS


def selected(source):
    return IfCondition(
        PythonExpression(
            ["'", source, "' in '", LaunchConfiguration("gate_source"), "'.split(',')"]
        )
    )


def generate_launch_description():
    survey = LaunchConfiguration("survey")
    routes = LaunchConfiguration("routes")
    odom = LaunchConfiguration("odom_topic")
    default_survey = os.path.join(
        get_package_share_directory("imav_bt"), "config", "arena.yaml"
    )
    default_routes = os.path.join(
        get_package_share_directory("imav_bt"), "config", "routes.yaml"
    )
    speeds = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in SPEEDS
    }
    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    local = ParameterValue(LaunchConfiguration("local_survey"), value_type=bool)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "survey",
                default_value=default_survey,
                description="Course table for traj_gen.",
            ),
            DeclareLaunchArgument(
                "routes",
                default_value=default_routes,
                description="Named waypoint routes.",
            ),
            *[
                DeclareLaunchArgument(
                    name, default_value=default, description=description
                )
                for name, (default, description) in SPEEDS.items()
            ],
            DeclareLaunchArgument(
                "stage_distance",
                default_value="1.0",
                description="Distance before the gate crossing entry used for staging.",
            ),
            DeclareLaunchArgument(
                "gate_source",
                default_value="gt",
                description="Comma-separated detectors feeding /gate_pose: "
                "gt surveyed test source, window YOLO pose. The flight "
                "course needs 'window'.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "odom_topic",
                default_value="/odometry",
                description="Estimator output every consumer reads.",
            ),
            DeclareLaunchArgument(
                "local_survey",
                default_value="false",
                description="Express survey points relative to its origin.",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/front_camera/rect/image_rect",
                description="Rectified image the window YOLO pose detector reads.",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/front_camera/rect/camera_info",
                description="camera_info matching image_topic; must carry the "
                "rectified K with D zeroed, or solvePnP double-corrects.",
            ),
            Node(
                package="imav_bt",
                executable="waypoint_corrector_node.py",
                name="waypoint_corrector",
                output="screen",
                parameters=[
                    {"survey": survey, "local_survey": local, "odom_topic": odom, **sim_time}
                ],
            ),
            Node(
                package="imav_bt",
                executable="traj_gen_node.py",
                name="traj_gen",
                output="screen",
                parameters=[
                    {
                        "survey": survey,
                        "routes": routes,
                        "local_survey": local,
                        "odom_topic": odom,
                        **speeds,
                        "stage_distance": ParameterValue(
                            LaunchConfiguration("stage_distance"), value_type=float
                        ),
                        **sim_time,
                    }
                ],
            ),
            Node(
                package="gt_gate_detector",
                executable="gt_gate_detector_node.py",
                name="gt_gate_detector",
                output="screen",
                condition=selected("gt"),
                parameters=[
                    os.path.join(
                        get_package_share_directory("gt_gate_detector"),
                        "config",
                        "detector.yaml",
                    ),
                    {
                        "survey": survey,
                        "local_survey": local,
                        "odom_topic": odom,
                        **sim_time,
                    },
                ],
            ),
            Node(
                package="imav_bt",
                executable="window_detector_node.py",
                name="window_detector",
                output="screen",
                condition=selected("window"),
                parameters=[
                    {
                        "image_topic": LaunchConfiguration("image_topic"),
                        "camera_info_topic": LaunchConfiguration(
                            "camera_info_topic"
                        ),
                        **sim_time,
                    }
                ],
            ),
        ]
    )
