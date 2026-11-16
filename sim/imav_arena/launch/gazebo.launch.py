import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from imav_arena.paths import gz_resource_path, gz_transport_ip

NVIDIA_GLX = "/usr/lib/x86_64-linux-gnu/libGLX_nvidia.so.0"
NVIDIA_EGL = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"


def render_env(gpu: str) -> dict:
    """Environment that decides whether Gazebo renders on the GPU or the CPU.

    Without this, glvnd hands Gazebo Mesa's llvmpipe even on a machine with a
    working NVIDIA card: the viewer stops responding and camera sensors drop to
    a few frames a second.

    The two halves are not interchangeable. The viewer draws through GLX, while
    the server renders camera sensors offscreen through EGL — steering only GLX
    leaves the server picking a software EGL device, and its cameras then return
    an untextured grey scene.
    """
    if gpu == "off" or (gpu == "auto" and not os.path.exists(NVIDIA_GLX)):
        return {}
    env = {
        "__NV_PRIME_RENDER_OFFLOAD": "1",
        "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
    }
    if os.path.exists(NVIDIA_EGL):
        env["__EGL_VENDOR_LIBRARY_FILENAMES"] = NVIDIA_EGL
    return env


def _launch_setup(context, *args, **kwargs):
    from imav_arena.derive_drone import derive as derive_airframe
    from imav_arena.derive_world import arena_source, derive, derive_room

    out_dir = LaunchConfiguration("world_dir").perform(context)
    source = arena_source(LaunchConfiguration("world_file").perform(context))
    model = LaunchConfiguration("model").perform(context)
    world = derive(out_dir, source, model)
    print(f"[imav_arena] derived world: {world}")

    if LaunchConfiguration("see_through").perform(context).lower() in ("true", "1"):
        room, faces = derive_room(out_dir)
        print(f"[imav_arena] see-through dark room: {room} ({faces} faces)")

    drone_dir = os.path.join(out_dir, "models", model)
    derived, removed = derive_airframe(drone_dir)
    print(
        f"[imav_arena] derived airframe: {derived} ({removed} collisions replaced)"
    )

    verbosity = LaunchConfiguration("verbose").perform(context)
    resource_path = gz_resource_path(os.path.join(out_dir, "models"))
    # Optimus laptops default to llvmpipe, which renders the sensor cameras on
    # the CPU at a few Hz. Offload to the NVIDIA GPU when its EGL vendor exists.
    nvidia_egl = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
    render = {"GZ_SIM_RESOURCE_PATH": resource_path}
    if os.path.isfile(nvidia_egl):
        render |= {
            "__NV_PRIME_RENDER_OFFLOAD": "1",
            "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
            "__EGL_VENDOR_LIBRARY_FILENAMES": nvidia_egl,
        }

    # Bridge the world's own clock, not the bare /clock: gz advertises /clock
    # but publishes nothing on it, and every node running on sim time then sits
    # with a clock frozen at zero, its timers never firing.
    world_name = os.path.splitext(os.path.basename(world))[0]
    gz_clock = f"/world/{world_name}/clock"
    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=[f"{gz_clock}@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        remappings=[(gz_clock, "/clock")],
    )
    server = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", "-v", verbosity, world],
        output="screen",
        additional_env=render,
    )
    viewer = ExecuteProcess(
        cmd=["gz", "sim", "-g", "-v", verbosity],
        output="screen",
        additional_env=render,
        condition=IfCondition(LaunchConfiguration("gui")),
    )
    return [server, viewer, clock]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world_dir",
                default_value="/tmp/arena_gz",
                description="Derived Garden world directory.",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="false",
                description="Open Gazebo viewer.",
            ),
            DeclareLaunchArgument(
                "model",
                default_value="x500_raptor",
                description="Derived airframe model.",
            ),
            DeclareLaunchArgument(
                "world_file",
                default_value="arena.sdf",
                description="Source world: arena.sdf or hangar.sdf.",
            ),
            DeclareLaunchArgument(
                "see_through",
                default_value="false",
                description="Make the dark room translucent to watch the drone "
                "inside it. Debug aid: the down camera sees through it too.",
            ),
            DeclareLaunchArgument("verbose", default_value="1"),
            DeclareLaunchArgument(
                "gpu",
                default_value="auto",
                description="auto: offload rendering to the NVIDIA card when "
                "one is present. off: leave it to glvnd, which means llvmpipe "
                "software rendering on this machine.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
