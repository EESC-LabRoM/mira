from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SENSOR = "/world/{world}/model/{model}_0/link/base_link/sensor"


def _setup(context, *args, **kwargs):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    prefix = SENSOR.format(world=value("world"), model=value("model"))
    image = f"{prefix}/front_camera/image"
    info = f"{prefix}/front_camera/camera_info"
    down = f"{prefix}/down_camera/image"
    down_info = f"{prefix}/down_camera/camera_info"
    cloud = "/scan/points/points"

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="sensor_bridge",
        output="screen",
        arguments=[
            f"{image}@sensor_msgs/msg/Image[gz.msgs.Image",
            f"{info}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            f"{down}@sensor_msgs/msg/Image[gz.msgs.Image",
            f"{down_info}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            f"{cloud}@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
        ],
        remappings=[
            (image, "/front_camera/image"),
            (info, "/front_camera/camera_info"),
            (down, "/down_camera/image"),
            (down_info, "/down_camera/camera_info"),
            (cloud, "/lidar/points"),
        ],
    )
    tf = Node(
        package="imav_arena",
        executable="sensor_tf.py",
        name="sensor_tf",
        output="screen",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )
    return [bridge, tf]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="arena_world"),
            DeclareLaunchArgument("model", default_value="x500_raptor"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            OpaqueFunction(function=_setup),
        ]
    )
