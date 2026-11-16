from __future__ import annotations

import os


def repo_root() -> str:
    override = os.environ.get("RAPTOR_REPO")
    if override:
        return override

    from ament_index_python.packages import get_package_share_directory

    share = get_package_share_directory("imav_arena")
    arena = os.path.realpath(os.path.join(share, "arena.sdf"))
    candidate = os.path.dirname(os.path.dirname(os.path.dirname(arena)))
    if os.path.isdir(os.path.join(candidate, "sim", "imav_arena")):
        return candidate
    return os.path.abspath(os.path.join(share, "..", "..", "..", ".."))


def px4_root() -> str:
    return os.environ.get("PX4_ROOT") or os.path.join(
        repo_root(), "app", "raptor", "px4", "px4_autopilot"
    )


def px4_binary() -> str:
    return os.path.join(px4_root(), "build", "px4_sitl_default", "bin", "px4")


def xrce_agent() -> str:
    """The Micro XRCE-DDS Agent binary PX4 talks to.

    Prefers the one raptor/fetch_xrce_agent.sh builds under .deps/. The snap
    named micro-xrce-dds-agent is 1.0.2 and cannot serve PX4's 2.x client, so
    falling back to PATH is a last resort, not the intent.
    """
    override = os.environ.get("XRCE_AGENT")
    if override:
        return override
    local = os.path.join(
        repo_root(), ".deps", "localroot", "usr", "local", "bin", "MicroXRCEAgent"
    )
    return local if os.path.exists(local) else "MicroXRCEAgent"


def px4_models() -> str:
    return os.environ.get("PX4_GZ_MODELS") or os.path.join(
        px4_root(), "Tools", "simulation", "gz", "models"
    )


def gz_transport_ip() -> str:
    """Address gz-transport advertises its services on.

    Left to itself, gz-transport walks the interface list and can settle on
    docker0's 172.17.0.1. That bridge sits DOWN on a machine that only runs
    docker occasionally, so every service advertised there is unreachable —
    including /gazebo/worlds. The viewer asks the server for the world list,
    never gets an answer, and retries forever behind a black window that never
    builds its scene. The simulation is single-host, so loopback is both
    reachable and the narrowest address that works.
    """
    return os.environ.get("GZ_IP") or "127.0.0.1"


def gz_resource_path(extra: str = "") -> str:
    from ament_index_python.packages import get_package_share_directory

    return os.pathsep.join(
        part
        for part in [
            extra,
            px4_models(),
            os.path.join(get_package_share_directory("imav_arena"), "models"),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ]
        if part
    )
