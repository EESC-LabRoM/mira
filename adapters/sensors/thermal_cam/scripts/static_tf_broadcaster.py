#!/usr/bin/env python3
import argparse

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def message(matrix, parent, child):
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.translation.x = matrix[0, 3]
    transform.transform.translation.y = matrix[1, 3]
    transform.transform.translation.z = matrix[2, 3]
    # scipy stays finite for 180 degree rotations, where w = 0 and the
    # closed-form trace formula divides by zero.
    x, y, z, w = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    transform.transform.rotation.x = x
    transform.transform.rotation.y = y
    transform.transform.rotation.z = z
    transform.transform.rotation.w = w
    return transform


class ThermalCamStaticTf(Node):
    def __init__(self, calibration_file, camera_name):
        super().__init__('thermal_cam_static_tf')
        storage = cv2.FileStorage(calibration_file, cv2.FILE_STORAGE_READ)
        if not storage.isOpened():
            raise RuntimeError(f'cannot open calibration file: {calibration_file}')
        base_t_camera = storage.getNode('base_link_T_camera_link').mat()
        storage.release()
        if base_t_camera is None or base_t_camera.shape != (4, 4):
            raise RuntimeError(
                f'{calibration_file}: base_link_T_camera_link must be a 4x4 matrix')
        camera_t_optical = np.array([
            [0.0, 0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        camera_link = f'{camera_name}_link'
        optical_frame = f'{camera_name}_optical_frame'
        stamp = self.get_clock().now().to_msg()
        transforms = [
            message(base_t_camera, 'base_link', camera_link),
            message(camera_t_optical, camera_link, optical_frame),
        ]
        for transform in transforms:
            transform.header.stamp = stamp
        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(transforms)


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--calibration-file', required=True)
    parser.add_argument('--camera-name', default='thermal_cam')
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = ThermalCamStaticTf(parsed.calibration_file, parsed.camera_name)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
