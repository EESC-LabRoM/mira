import os

import cv2
from ament_index_python.packages import get_package_share_directory


def default_config_path() -> str:
    return os.path.join(
        get_package_share_directory("thermal_cam"), "config", "thermal_config.yaml")


def calibration_path(config: dict) -> str:
    return os.path.join(
        get_package_share_directory("mira_description"), "calibration",
        f"calibration_thermal_{config['airframe_version']}.yaml")


def _to_python(node):
    if node.isMap():
        return {key: _to_python(node.getNode(key)) for key in node.keys()}
    if node.isInt():
        return int(node.real())
    if node.isReal():
        return node.real()
    if node.isString():
        return node.string()
    return None


def _require(config: dict, key: str, kind):
    value = config.get(key)
    # FileStorage reads "1" as int; accept it where a float is expected.
    if kind is float and type(value) is int:
        value = float(value)
    if type(value) is not kind:
        raise RuntimeError(f"thermal config: {key} must be {kind.__name__}, got {value!r}")
    config[key] = value
    return value


def load_config(path: str) -> dict:
    storage = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise RuntimeError(f"cannot open thermal config: {path}")
    try:
        config = _to_python(storage.root())
    finally:
        storage.release()

    for key in ("airframe_version", "camera_name", "i2c_device", "raw_topic",
                "viz_topic"):
        _require(config, key, str)
    for key in ("i2c_address", "min_hot_px"):
        _require(config, key, int)
    for key in ("refresh_rate_hz", "emissivity", "reflected_temp_offset_c",
                "hot_threshold_c", "viz_min_c", "viz_max_c"):
        _require(config, key, float)

    if config["refresh_rate_hz"] not in (0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0):
        raise RuntimeError("thermal config: refresh_rate_hz must be one of "
                           "0.5, 1, 2, 4, 8, 16, 32")
    if not 0.0 < config["emissivity"] <= 1.0:
        raise RuntimeError("thermal config: emissivity must be in (0, 1]")
    if config["viz_max_c"] <= config["viz_min_c"]:
        raise RuntimeError("thermal config: viz_max_c must be greater than viz_min_c")
    if config["min_hot_px"] < 1:
        raise RuntimeError("thermal config: min_hot_px must be at least 1")
    if not config["camera_name"]:
        raise RuntimeError("thermal config: camera_name must not be empty")
    return config
