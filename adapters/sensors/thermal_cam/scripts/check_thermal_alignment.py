#!/usr/bin/env python3
import argparse
import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

CAMERA_T_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


class ThermalAlignmentCheck(Node):
    """Print where the hot spot lies in base_link, to compare with the real one."""

    def __init__(self, calibration_file, topic, hfov, vfov, percentile):
        super().__init__("thermal_alignment_check")
        storage = cv2.FileStorage(calibration_file, cv2.FILE_STORAGE_READ)
        base_t_camera = storage.getNode("base_link_T_camera_link").mat()
        storage.release()
        self.rotation = base_t_camera[:3, :3] @ CAMERA_T_OPTICAL
        self.tan = (math.tan(math.radians(hfov / 2.0)),
                    math.tan(math.radians(vfov / 2.0)))
        self.percentile = percentile
        self.create_subscription(Image, topic, self.on_image, SENSOR_QOS)
        print(f"watching {topic}; hold a warm object off to one side")

    def on_image(self, msg):
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
        ys, xs = np.nonzero(frame >= np.percentile(frame, self.percentile))
        du = (xs.mean() + 0.5) / msg.width * 2.0 - 1.0
        dv = (ys.mean() + 0.5) / msg.height * 2.0 - 1.0
        ray = self.rotation @ np.array([du * self.tan[0], dv * self.tan[1], 1.0])
        nose = math.degrees(math.atan2(ray[0], -ray[2]))
        left = math.degrees(math.atan2(ray[1], -ray[2]))
        print(f"pixel u={xs.mean():5.1f} v={ys.mean():5.1f}  ->  "
              f"{abs(nose):4.1f} deg {'NOSE' if nose > 0 else 'TAIL'},  "
              f"{abs(left):4.1f} deg {'LEFT' if left > 0 else 'RIGHT'}", flush=True)


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--calibration-file", required=True)
    parser.add_argument("--topic", default="/thermal/image_viz")
    parser.add_argument("--hfov", type=float, default=55.0)
    parser.add_argument("--vfov", type=float, default=35.0)
    parser.add_argument("--percentile", type=float, default=95.0)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = ThermalAlignmentCheck(parsed.calibration_file, parsed.topic,
                                 parsed.hfov, parsed.vfov, parsed.percentile)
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
