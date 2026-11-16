import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from imav_arena.airframe import config_path
from imav_arena.paths import gz_resource_path, px4_binary, px4_root


def _activation_params(activation_source, auto_alt, model):
    directory = tempfile.mkdtemp(prefix="raptor_px4_params_")
    path = os.path.join(directory, "px4-rc.params")
    with open(path, "w") as stream:
        stream.write(
            "#!/bin/sh\n"
            f"param set RLT_ACTIV_SRC {activation_source}\n"
            f"param set RLT_AUTO_ALT {auto_alt}\n"
            # Vision aiding from gz_mocap_bridge (#66). 11 = HPOS|VPOS|YAW.
            "param set EKF2_EV_CTRL 11\n"
            "param set EKF2_HGT_REF 3\n"
            "param set EKF2_GPS_CTRL 0\n"
            # "Yaw estimate error" tests mag_test_ratio, not the vision yaw.
            "param set EKF2_MAG_TYPE 5\n"
            "param set SYS_HAS_MAG 0\n"
        )
        vehicle = os.path.join(os.path.dirname(config_path()), f"{model}.params")
        if os.path.exists(vehicle):
            stream.write(open(vehicle).read())
    os.chmod(path, 0o755)
    return directory


def _launch_setup(context, *args, **kwargs):
    root = px4_root()
    binary = px4_binary()
    if not os.path.isfile(binary):
        raise SystemExit(f"PX4 SITL is not built: {binary}")

    def value(name):
        return LaunchConfiguration(name).perform(context)

    params_dir = _activation_params(
        value("activation_source"), value("auto_alt"), value("model")
    )

    px4 = ExecuteProcess(
        cmd=[binary, "-d"],
        cwd=root,
        output="screen",
        additional_env={
            "PX4_GZ_WORLDS": value("world_dir"),
            "PX4_GZ_WORLD": value("world"),
            "PX4_GZ_MODEL": value("model"),
            "PX4_GZ_MODEL_POSE": value("spawn_pose"),
            "PX4_SYS_AUTOSTART": value("airframe"),
            # rcS appends the ROMFS dir to PATH, so an earlier entry wins.
            "PATH": os.pathsep.join([params_dir, os.environ.get("PATH", "")]),
            "PX4_SIMULATOR": "gz",
            "HEADLESS": "1",
            "GZ_SIM_RESOURCE_PATH": gz_resource_path(
                os.path.join(value("world_dir"), "models")
            ),
        },
    )

    agent = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", value("agent_port")],
        output="screen",
        condition=IfCondition(LaunchConfiguration("with_agent")),
    )
    mocap = Node(
        package="imav_arena",
        executable="gz_mocap_bridge.py",
        parameters=[
            {
                "world": value("world"),
                "model": f"{value('model')}_0",
                "base_link_offset_m": ParameterValue(
                    LaunchConfiguration("base_link_offset_m"), value_type=float
                ),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "local_flu": ParameterValue(
                    LaunchConfiguration("local_flu"), value_type=bool
                ),
            }
        ],
        output="screen",
    )

    return [agent, mocap, TimerAction(period=2.0, actions=[px4])]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("world_dir", default_value="/tmp/arena_gz"),
            DeclareLaunchArgument("world", default_value="arena_world"),
            DeclareLaunchArgument(
                "model",
                default_value="x500_raptor",
                description="Airframe model name.",
            ),
            DeclareLaunchArgument(
                "spawn_pose",
                default_value="-2.25,-6.0,0.3,0,0,0",
                description="Spawn pose in arena.",
            ),
            DeclareLaunchArgument(
                "airframe",
                default_value="4001",
                description="PX4 airframe autostart ID.",
            ),
            DeclareLaunchArgument(
                "activation_source",
                default_value="2",
                description="RLT_ACTIV_SRC.",
            ),
            DeclareLaunchArgument(
                "auto_alt",
                default_value="1.5",
                description="RLT_AUTO_ALT [m].",
            ),
            DeclareLaunchArgument("agent_port", default_value="8888"),
            DeclareLaunchArgument("with_agent", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("local_flu", default_value="false"),
            DeclareLaunchArgument(
                "base_link_offset_m",
                default_value="0.24",
                description="Height of base_link above the model frame: 0.24 "
                "for the x500 models, 0 for mira.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
