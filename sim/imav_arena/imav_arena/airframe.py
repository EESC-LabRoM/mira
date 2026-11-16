import os
import yaml

_CACHE = {}


def config_path():
    override = os.environ.get("RAPTOR_AIRFRAME")
    if override:
        return override
    here = os.path.dirname(os.path.abspath(__file__))
    local = os.path.join(here, "..", "config", "airframe.yaml")
    if os.path.exists(local):
        return os.path.abspath(local)
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(
        get_package_share_directory("imav_arena"), "config", "airframe.yaml"
    )


def load():
    path = config_path()
    if path not in _CACHE:
        with open(path) as f:
            _CACHE[path] = yaml.safe_load(f)
    return _CACHE[path]


def collision_box():
    c = load()["collision"]
    return c["front_m"], c["side_m"], c["height_m"]


def map_box(heading="y"):
    front, side, height = collision_box()
    return (side, front, height) if heading == "y" else (front, side, height)


def lidar_mount_rpy_deg():
    return tuple(load()["lidar"]["rpy_deg"])


def lidar_mount_pitch_deg():
    return -lidar_mount_rpy_deg()[1]


def lidar_origin_m():
    return tuple(load()["lidar"]["origin_m"])


def camera_mount(name):
    camera = load()["cameras"][name]
    return tuple(camera["origin_m"]), tuple(camera["rpy_deg"])


def camera_hfov_deg(name):
    return float(load()["cameras"][name]["hfov_deg"])


def gripper_mount():
    g = load()["gripper"]
    return tuple(g["origin_m"])


def gripper_probe_m():
    return float(load()["gripper"]["probe_m"])


def wrist_angles_deg():
    g = load()["gripper"]
    return g["wrist_grasp_deg"], g["wrist_contact_deg"]


def lidar_native_fov_deg():
    return tuple(load()["lidar"]["native_fov_deg"])


def lidar_body_band_deg():
    lo, hi = lidar_native_fov_deg()
    p = lidar_mount_pitch_deg()
    return lo - p, hi - p
