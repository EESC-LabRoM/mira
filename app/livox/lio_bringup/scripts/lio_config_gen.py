#!/usr/bin/env python3
import argparse
import os
import sys

import cv2
import numpy as np
from lio_config import load_runtime_config

LOG_PREFIX = "[lio_config_gen]"




def load_config(hw_config_path: str, calib_dir: str,
                overrides: dict | None = None) -> dict:
    '''Loads FAST-LIO2 runtime tuning and airframe calibration.'''

    config = load_runtime_config(hw_config_path, overrides=overrides)

    calib_path = os.path.join(calib_dir, f"calibration_lidar_{config['airframe_version']}.yaml")
    cal = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
    if not cal.isOpened():
        raise Exception(f"{LOG_PREFIX} cannot open calibration: {calib_path}")
    imu_T_lidar = cal.getNode("imu_T_lidar").mat()
    base_link_T_lidar = cal.getNode("base_link_T_lidar").mat()
    cal.release()
    for name, transform in (
            ("imu_T_lidar", imu_T_lidar),
            ("base_link_T_lidar", base_link_T_lidar)):
        if transform is None or transform.shape != (4, 4):
            raise Exception(f"{LOG_PREFIX} {name} must be 4x4 in {calib_path}")
        config[name] = transform

    # The IMU the estimator actually integrates decides both the LiDAR-IMU
    # extrinsic it needs and the frame its body-frame output lands in.
    # imu_T_lidar is the Mid-360's INTERNAL IMU; it is meaningless for PX4
    # samples, which the adapter already expresses in base_link.
    if config["imu_source"] == "pixhawk":
        config["estimator_imu_T_lidar"] = base_link_T_lidar
        config["base_link_T_estimator_imu"] = np.eye(4)
        config["estimator_imu_frame"] = config["body_frame"]
    else:
        config["estimator_imu_T_lidar"] = imu_T_lidar
        config["base_link_T_estimator_imu"] = (
            base_link_T_lidar @ np.linalg.inv(imu_T_lidar))
        config["estimator_imu_frame"] = config["imu_frame"]

    return config


def format_double(value) -> str:
    '''Formats a double so its literal token always carries a decimal point or
    exponent. rclcpp infers a ROS parameter's type from the YAML literal, not
    from the C++ declaration; a declared-double parameter (e.g.
    mapping.extrinsic_T / extrinsic_R) rejects a bare integer token like "0"
    with InvalidParameterTypeException at declare time. %.15g keeps values
    like -0.02329 and 0.0001 exact; ".0" is appended only when the default
    formatting produced a bare integer literal.'''

    text = f"{float(value):.15g}"
    has_decimal_marker = ('.' in text or 'e' in text or 'E' in text or
                          "inf" in text or "nan" in text)
    if not has_decimal_marker:
        text += ".0"
    return text


def format_bool(value) -> str:
    '''Renders a 0/1 config flag as the true/false literal ROS parameters take'''

    return "true" if value else "false"


def write_fastlio_params(config: dict, out_path: str) -> None:
    '''Writes the ROS 2 parameter file FAST-LIO2 reads. Never hand-edited.'''

    estimator_imu_T_lidar = config["estimator_imu_T_lidar"]
    extrinsic_T = [format_double(estimator_imu_T_lidar[i, 3]) for i in range(3)]
    extrinsic_R = [
        format_double(estimator_imu_T_lidar[r, c]) for r in range(3) for c in range(3)]
    body_T_imu_values = [
        format_double(value) for value in config["base_link_T_estimator_imu"].flat]

    lines = [
        "# GENERATED FILE - DO NOT EDIT.",
        "# Produced by lio_config_gen from lio_bringup/config/hw_config.yaml",
        f"# and lio_bringup/Data/calibration_lidar_{config['airframe_version']}.yaml.",
        "# Edit those, then re-run the generator. Hand edits are overwritten.",
        "#",
        "# mapping.extrinsic_T/R below is the LiDAR-to-IMU offset for the",
        f"# selected imu_source ({config['imu_source']}), and publish.body_T_imu",
        "# maps that IMU frame onto base_link.",
        "/**:",
        "    ros__parameters:",
        f"        use_sim_time: {format_bool(config['use_sim_time'])}",
        "        feature_extract_enable: false",
        f"        point_filter_num: {config['point_filter_num']}",
        f"        max_iteration: {config['max_iteration']}",
        f"        filter_size_surf: {format_double(config['filter_size_surf_m'])}",
        f"        filter_size_map: {format_double(config['filter_size_map_m'])}",
        f"        cube_side_length: {format_double(config['cube_side_length_m'])}",
        "        runtime_pos_log_enable: false",
        "        map_file_path: \"./test.pcd\"",
        "",
        "        common:",
        f"            lid_topic: \"{config['lid_topic']}\"",
        f"            imu_topic: \"{config['imu_topic']}\"",
        f"            time_sync_en: {format_bool(config['time_sync_en'])}",
        "            time_offset_lidar_to_imu: "
        f"{format_double(config['time_offset_lidar_to_imu_sec'])}",
        "",
        "        preprocess:",
        f"            lidar_type: {config['lidar_type']}",
        f"            scan_line: {config['scan_line']}",
        f"            blind: {format_double(config['blind_m'])}",
        f"            timestamp_unit: {config['timestamp_unit']}",
        f"            scan_rate: {config['scan_rate_hz']}",
        "",
        "        mapping:",
        f"            acc_cov: {format_double(config['acc_cov'])}",
        f"            gyr_cov: {format_double(config['gyr_cov'])}",
        f"            b_acc_cov: {format_double(config['b_acc_cov'])}",
        f"            b_gyr_cov: {format_double(config['b_gyr_cov'])}",
        f"            fov_degree: {format_double(config['fov_degree'])}",
        f"            det_range: {format_double(config['det_range_m'])}",
        f"            extrinsic_est_en: {format_bool(config['extrinsic_est_en'])}",
        f"            extrinsic_T: [ {', '.join(extrinsic_T)} ]",
        f"            extrinsic_R: [ {', '.join(extrinsic_R)} ]",
        "",
        "        publish:",
        f"            world_frame: \"{config['world_frame']}\"",
        f"            body_frame: \"{config['body_frame']}\"",
        f"            imu_frame: \"{config['estimator_imu_frame']}\"",
        "            odom_topic: \"/Odometry\"",
        f"            tf_en: {format_bool(config['publish_tf'])}",
        f"            body_T_imu: [ {', '.join(body_T_imu_values)} ]",
        f"            path_en: {format_bool(config['publish_path'])}",
        "            effect_map_en: false",
        f"            map_en: {format_bool(config['publish_map'])}",
        f"            scan_publish_en: {format_bool(config['publish_scan'])}",
        f"            dense_publish_en: {format_bool(config['publish_dense_scan'])}",
        f"            scan_bodyframe_pub_en: {format_bool(config['publish_scan_bodyframe'])}",
        "",
        "        pcd_save:",
        f"            pcd_save_en: {format_bool(config['pcd_save_en'])}",
        f"            interval: {config['pcd_save_interval']}",
    ]

    with open(out_path, 'w') as f:
        f.write('\n'.join(lines) + '\n')






def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate the FAST-LIO2 parameter file.")
    parser.add_argument("--hw-config", required=True,
                        help="Path to lio_bringup config/hw_config.yaml.")
    parser.add_argument("--calib-dir", required=True,
                        help="Directory holding calibration_lidar_<airframe_version>.yaml.")
    parser.add_argument("--out", required=True,
                        help="Parameter file to write.")
    parser.add_argument("--override", action="append", default=[],
                        metavar="KEY=VALUE",
                        help="Override a scalar hw_config key. Repeatable.")
    return parser.parse_args()


def parse_overrides(tokens: list) -> dict:
    '''Parses --override KEY=VALUE tokens into a dict, first '=' splits.'''

    overrides = {}
    for token in tokens:
        key, separator, value = token.partition("=")
        if not separator or not key:
            raise RuntimeError("--override expects KEY=VALUE")
        overrides[key] = value
    return overrides


def main() -> int:
    args = parse_args()

    try:
        config = load_config(
            args.hw_config, args.calib_dir, parse_overrides(args.override))
        write_fastlio_params(config, args.out)
    except Exception as e:
        # Launch generates parameters before starting FAST-LIO2. Fail loudly
        # rather than allowing a stale parameter file to run.
        print(f"{LOG_PREFIX} An error occurred:", e, file=sys.stderr)
        return 1

    print(f"{LOG_PREFIX} wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
