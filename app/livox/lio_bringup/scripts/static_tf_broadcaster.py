#!/usr/bin/env python3

import argparse
import os
import sys

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lio_config import IMU_SOURCE_TOPICS  # noqa: E402


def _validate_rigid_transform(transform: np.ndarray, name: str) -> np.ndarray:
    transform = np.asarray(transform, dtype=float)
    valid = (
        transform.shape == (4, 4)
        and np.isfinite(transform).all()
        and np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9)
        and np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-9)
        and np.isclose(np.linalg.det(transform[:3, :3]), 1.0, atol=1e-9)
    )
    if not valid:
        raise ValueError(f"{name} must be a finite 4x4 rigid transform")
    return transform


def _quaternion_from_rotation(rotation: np.ndarray) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    q = np.empty(4)
    trace = np.trace(matrix)
    if trace > matrix[3, 3]:
        largest = trace
        q[3] = trace
        q[2] = matrix[1, 0] - matrix[0, 1]
        q[1] = matrix[0, 2] - matrix[2, 0]
        q[0] = matrix[2, 1] - matrix[1, 2]
    else:
        i = 0
        if matrix[1, 1] > matrix[0, 0]:
            i = 1
        if matrix[2, 2] > matrix[i, i]:
            i = 2
        j = (i + 1) % 3
        k = (j + 1) % 3
        largest = matrix[i, i] - matrix[j, j] - matrix[k, k] + matrix[3, 3]
        q[i] = largest
        q[j] = matrix[j, i] + matrix[i, j]
        q[k] = matrix[k, i] + matrix[i, k]
        q[3] = matrix[k, j] - matrix[j, k]
    # Normalize by the component the branch just maximized. Dividing by q[3]
    # instead only works for the trace branch and blows up on a half turn,
    # where w is exactly zero.
    q *= 0.5 / np.sqrt(largest * matrix[3, 3])
    return q


def _message_from_matrix(matrix: np.ndarray, parent: str, child: str) -> TransformStamped:
    message = TransformStamped()
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x = matrix[0, 3]
    message.transform.translation.y = matrix[1, 3]
    message.transform.translation.z = matrix[2, 3]
    quaternion = _quaternion_from_rotation(matrix[:3, :3])
    message.transform.rotation.x = quaternion[0]
    message.transform.rotation.y = quaternion[1]
    message.transform.rotation.z = quaternion[2]
    message.transform.rotation.w = quaternion[3]
    return message


def transform_to_matrix(message: TransformStamped) -> np.ndarray:
    q = message.transform.rotation
    quaternion = np.array([q.x, q.y, q.z, q.w], dtype=float)
    quaternion /= np.linalg.norm(quaternion)
    x, y, z, w = quaternion
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    matrix[:3, 3] = [
        message.transform.translation.x,
        message.transform.translation.y,
        message.transform.translation.z,
    ]
    return matrix


def build_transforms(base_t_lidar, imu_t_lidar, parent_frame, lidar_frame,
                     imu_frame, imu_source):
    '''Builds the two static edges for the SELECTED IMU.

    imu_frame names the IMU the estimator integrates, so its pose follows
    imu_source. Publishing the Mid-360's internal-IMU pose while the estimator
    runs on PX4 samples would put imu_frame 2.6 cm and a 30 deg pitch plus a
    180 deg yaw away from the frame those samples are actually expressed in.'''

    if imu_source not in IMU_SOURCE_TOPICS:
        raise ValueError(
            "imu_source must be one of " + ", ".join(sorted(IMU_SOURCE_TOPICS)))
    frames = (parent_frame, lidar_frame, imu_frame)
    if any(not frame for frame in frames) or len(set(frames)) != len(frames):
        raise ValueError("frame names must be distinct non-empty strings")
    base_t_lidar = _validate_rigid_transform(base_t_lidar, "base_link_T_lidar")
    imu_t_lidar = _validate_rigid_transform(imu_t_lidar, "imu_T_lidar")
    if imu_source == "pixhawk":
        # px4_imu_adapter rotates SensorCombined FRD -> FLU and applies no
        # lever arm, which declares base_link's origin to BE the Pixhawk IMU.
        # The same assumption is what makes base_link_T_lidar the estimator's
        # LiDAR-IMU extrinsic, so the two cannot disagree.
        base_t_imu = np.eye(4)
    else:
        base_t_imu = base_t_lidar @ np.linalg.inv(imu_t_lidar)
    return [
        _message_from_matrix(base_t_lidar, parent_frame, lidar_frame),
        _message_from_matrix(base_t_imu, parent_frame, imu_frame),
    ]


def load_calibration(path: str):
    storage = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        raise RuntimeError(f"cannot open calibration file: {path}")
    try:
        base_t_lidar = storage.getNode("base_link_T_lidar").mat()
        imu_t_lidar = storage.getNode("imu_T_lidar").mat()
    finally:
        storage.release()
    if base_t_lidar is None or imu_t_lidar is None:
        raise RuntimeError(f"calibration file lacks required transforms: {path}")
    return base_t_lidar, imu_t_lidar


class CalibrationStaticTfBroadcaster(Node):
    def __init__(self, calibration_file: str, parent_frame: str, lidar_frame: str,
                 imu_frame: str, imu_source: str):
        super().__init__("calibration_static_tf_broadcaster")
        base_t_lidar, imu_t_lidar = load_calibration(calibration_file)
        transforms = build_transforms(
            base_t_lidar, imu_t_lidar, parent_frame, lidar_frame, imu_frame,
            imu_source)
        stamp = self.get_clock().now().to_msg()
        for transform in transforms:
            transform.header.stamp = stamp
        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(transforms)
        self.get_logger().info(
            f"Published {parent_frame} -> {lidar_frame} and {parent_frame} -> "
            f"{imu_frame} for the {imu_source} IMU")


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--calibration-file", required=True)
    parser.add_argument("--parent-frame", required=True)
    parser.add_argument("--lidar-frame", required=True)
    parser.add_argument("--imu-frame", required=True)
    parser.add_argument("--imu-source", required=True,
                        choices=sorted(IMU_SOURCE_TOPICS))
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = CalibrationStaticTfBroadcaster(
        parsed.calibration_file, parsed.parent_frame, parsed.lidar_frame,
        parsed.imu_frame, parsed.imu_source)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
