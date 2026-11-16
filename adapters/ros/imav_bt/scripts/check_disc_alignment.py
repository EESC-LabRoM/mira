#!/usr/bin/env python3
import argparse
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class DiscCheck(Node):
    def __init__(self, samples, tolerance):
        super().__init__("disc_alignment_check")
        self.samples = samples
        self.tolerance = tolerance
        self.passed = None
        self.points = []
        config = os.path.join(get_package_share_directory("imav_bt"), "config", "missions.yaml")
        with open(config) as stream:
            self.survey = yaml.safe_load(stream)["missions"]["mission4"]["disc_m"]
        self.create_subscription(PoseStamped, "/sam3/target_disc", self.on_disc, 10)

    def on_disc(self, message):
        if message.header.frame_id != "odom":
            self.get_logger().error(f"wrong frame {message.header.frame_id!r}")
            rclpy.shutdown()
            return
        p = message.pose.position
        point = (float(p.x), float(p.y), float(p.z))
        self.points.append(point)
        print(f"sample {len(self.points)}/{self.samples}: disc={point} survey_error={math.dist(point, self.survey):.3f}m")
        if len(self.points) < self.samples:
            return
        spread = max(max(axis) - min(axis) for axis in zip(*self.points[-self.samples:]))
        self.passed = spread <= self.tolerance
        print(f"disc latch: spread={spread:.3f}m limit={self.tolerance:.3f}m {'PASS' if self.passed else 'FAIL'}")
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=3)
    parser.add_argument("--spread-m", type=float, default=0.06)
    parser.add_argument("--timeout", type=float, default=30.0)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = DiscCheck(args.samples, args.spread_m)
    timer = node.create_timer(args.timeout, rclpy.shutdown)
    rclpy.spin(node)
    timer.cancel()
    count = len(node.points)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    if count < args.samples:
        parser.error(f"received {count}/{args.samples} target-disc samples")
    if not node.passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
