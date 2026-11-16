#!/usr/bin/env python3
import argparse

import cv2
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


class PayloadStaticTf(Node):
    """base_link -> cone_release, from the as-built payload calibration."""

    def __init__(self, calibration_file, frame):
        super().__init__("payload_static_tf")
        storage = cv2.FileStorage(calibration_file, cv2.FILE_STORAGE_READ)
        base_t_release = storage.getNode("base_link_T_cone_release").mat()
        storage.release()

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = frame
        transform.transform.translation.x = base_t_release[0, 3]
        transform.transform.translation.y = base_t_release[1, 3]
        transform.transform.translation.z = base_t_release[2, 3]
        x, y, z, w = Rotation.from_matrix(base_t_release[:3, :3]).as_quat()
        transform.transform.rotation.x = x
        transform.transform.rotation.y = y
        transform.transform.rotation.z = z
        transform.transform.rotation.w = w

        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(transform)
        self.get_logger().info(
            f"payload TF: base_link -> {frame} "
            f"({base_t_release[0, 3]:.4f}, {base_t_release[1, 3]:.4f}, "
            f"{base_t_release[2, 3]:.4f})"
        )


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--calibration-file", required=True)
    parser.add_argument("--frame", default="cone_release")
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = PayloadStaticTf(parsed.calibration_file, parsed.frame)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
