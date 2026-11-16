#!/usr/bin/env python3
from __future__ import annotations

import os

import cv2

OPERATIONAL_PRESETS = {"bag_preset", "deploy_preset"}

# The estimator's IMU input is selected by imu_source, never by naming a topic
# directly: the source also decides which extrinsic the estimator needs, so a
# hand-set topic could silently pair Pixhawk samples with the Mid-360's
# internal-IMU extrinsic.
IMU_SOURCE_TOPICS = {
    "livox": "/livox/imu",          # Mid-360 built-in IMU, saturates at +/-4 g
    "pixhawk": "/lio/pixhawk_imu",  # px4_imu_adapter output, base_link FLU
}


def filestorage_to_python(node):
    if node.isMap():
        return {key: filestorage_to_python(node.getNode(key)) for key in node.keys()}
    if node.isSeq():
        return [filestorage_to_python(node.at(i)) for i in range(node.size())]
    if node.isInt():
        return int(node.real())
    if node.isReal():
        return node.real()
    if node.isString():
        return node.string()
    return None


def read_filestorage(path: str) -> dict:
    storage = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise RuntimeError(f"cannot open hardware config: {path}")
    try:
        return filestorage_to_python(storage.root())
    finally:
        storage.release()


def _merge(target: dict, overrides: dict) -> dict:
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(target.get(key), dict):
            _merge(target[key], value)
        else:
            target[key] = value
    return target


def selected_presets(config: dict) -> list[str]:
    raw = config.get("lio_preset", "")
    if not isinstance(raw, str):
        raise RuntimeError("lio_preset must be a comma-separated string")
    names = [name for name in raw.replace(" ", "").split(",") if name]
    if not names:
        raise RuntimeError("lio_preset must select one operational preset")
    return names


def apply_preset(config: dict) -> dict:
    presets = config.get("presets")
    if not isinstance(presets, dict):
        raise RuntimeError("presets must be a mapping")
    for name in selected_presets(config):
        override = presets.get(name)
        if not isinstance(override, dict):
            raise RuntimeError(f"unknown preset: {name}")
        _merge(config, override)
    return config


def apply_overrides(config: dict, overrides: dict | None) -> dict:
    '''Applies scalar command-line overrides over the effective config.

    Runs after apply_preset and before validate_runtime_config so a replayed
    override still goes through every runtime check and still derives
    imu_topic/bag_path. The key must already exist: the override mechanism
    retunes an existing knob, it never introduces one. The value is coerced to
    the type already in the config, because everything downstream (and the
    validators) rely on int/float/str being exact. The FileStorage loader
    never produces bool, so there is no bool branch.'''

    if not overrides:
        return config
    for key, raw in overrides.items():
        if key not in config:
            raise RuntimeError(f"unknown override key: {key}")
        current = config[key]
        if isinstance(current, int) and not isinstance(current, bool):
            config[key] = int(raw)
        elif isinstance(current, float):
            config[key] = float(raw)
        elif isinstance(current, str):
            config[key] = raw
        else:
            raise RuntimeError(f"override key is not a scalar: {key}")
    return config


def _require_int_bool(config: dict, key: str, expected: int) -> None:
    value = config.get(key)
    if type(value) is not int or value not in (0, 1):
        raise RuntimeError(f"{key} must be integer 0 or 1")
    if value != expected:
        raise RuntimeError(f"{key} must be {expected} in {config['runtime_mode']} mode")


def validate_runtime_config(
    config: dict, *, require_bag_present: bool = False
) -> dict:
    source = config.get("imu_source")
    if source not in IMU_SOURCE_TOPICS:
        raise RuntimeError(
            "imu_source must be one of " + ", ".join(sorted(IMU_SOURCE_TOPICS)))
    if config.get("imu_topic") is not None:
        raise RuntimeError("imu_topic is derived from imu_source; remove it")
    config["imu_topic"] = IMU_SOURCE_TOPICS[source]

    names = selected_presets(config)
    operational = [name for name in names if name in OPERATIONAL_PRESETS]
    if len(operational) != 1:
        raise RuntimeError("select exactly one of bag_preset or deploy_preset")

    mode = "bag" if operational[0] == "bag_preset" else "deploy"
    config["runtime_mode"] = mode
    if mode == "deploy":
        _require_int_bool(config, "bag", 0)
        _require_int_bool(config, "use_sim_time", 0)
        if config.get("lid_topic") != "/livox/lidar":
            raise RuntimeError("deploy_preset lid_topic must be /livox/lidar")
        return config

    _require_int_bool(config, "bag", 1)
    _require_int_bool(config, "use_sim_time", 1)
    bag_dir = config.get("bag_dir")
    bag_name = config.get("bag_name")
    if not isinstance(bag_dir, str) or not os.path.isabs(bag_dir):
        raise RuntimeError("bag_dir must be an absolute path")
    if not isinstance(bag_name, str) or not bag_name or "/" in bag_name:
        raise RuntimeError("bag_name must be a non-empty rosbag2 directory name")
    bag_path = os.path.join(bag_dir, bag_name)
    metadata_path = os.path.join(bag_path, "metadata.yaml")
    if require_bag_present and not os.path.isfile(metadata_path):
        raise RuntimeError(f"bag metadata does not exist: {metadata_path}")
    config["bag_path"] = bag_path

    for key in ("start_time_sec", "playback_delay_sec"):
        value = config.get(key)
        if not isinstance(value, (int, float)) or value < 0:
            raise RuntimeError(f"{key} must be non-negative")
    rate = config.get("playback_rate")
    if not isinstance(rate, (int, float)) or rate <= 0:
        raise RuntimeError("playback_rate must be positive")

    if config.get("lid_topic") != "/livox/lidar":
        raise RuntimeError("bag lid_topic must be /livox/lidar")
    return config


def load_runtime_config(
    path: str, *, require_bag_present: bool = False, overrides: dict | None = None
) -> dict:
    config = read_filestorage(path)
    overrides = dict(overrides or {})
    preset = overrides.pop("lio_preset", None)
    if preset is not None:
        config["lio_preset"] = preset
    return validate_runtime_config(
        apply_overrides(apply_preset(config), overrides),
        require_bag_present=require_bag_present,
    )
