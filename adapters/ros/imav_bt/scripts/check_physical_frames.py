#!/usr/bin/env python3
import csv
import math

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class FrameCheck(Node):
    def __init__(self):
        super().__init__("physical_frame_check")
        self.declare_parameter("output", "/tmp/physical_frame_check.csv")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.lio = self.px4 = self.lio_zero = self.px4_zero = None
        self.file = open(self.get_parameter("output").value, "w", newline="")
        self.csv = csv.writer(self.file)
        self.csv.writerow(
            [
                "time",
                "lio_x",
                "lio_y",
                "lio_z",
                "lio_yaw",
                "px4_x",
                "px4_y",
                "px4_z",
                "px4_heading",
                "relative_error_x",
                "relative_error_y",
                "relative_error_z",
                "relative_yaw_error",
                "pad_heading_offset",
                "displacement_rotation",
            ]
        )
        self.create_subscription(Odometry, "/lio/odometry", self.on_lio, qos)
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self.on_px4,
            qos,
        )
        self.create_timer(0.5, self.report)
        self.get_logger().info("hold the disarmed drone still on the pad for two seconds")

    def on_lio(self, msg):
        p = msg.pose.pose.position
        self.lio = (p.x, p.y, p.z, yaw(msg.pose.pose.orientation))

    def on_px4(self, msg):
        self.px4 = (msg.x, msg.y, msg.z, msg.heading)

    def report(self):
        if self.lio is None or self.px4 is None:
            return
        if self.lio_zero is None:
            self.lio_zero, self.px4_zero = self.lio, self.px4
            pad_offset = wrap(-self.px4[3] - self.lio[3])
            self.get_logger().info(
                f"zeroed: LIO={self.lio}, PX4 NED={self.px4}, "
                f"pad heading offset={pad_offset:+.3f} rad"
            )
        lr = tuple(self.lio[i] - self.lio_zero[i] for i in range(3))
        pr = (
            self.px4[0] - self.px4_zero[0],
            -(self.px4[1] - self.px4_zero[1]),
            -(self.px4[2] - self.px4_zero[2]),
        )
        ly = wrap(self.lio[3] - self.lio_zero[3])
        py = -wrap(self.px4[3] - self.px4_zero[3])
        error = tuple(pr[i] - lr[i] for i in range(3))
        yaw_error = wrap(py - ly)
        distance = math.hypot(lr[0], lr[1])
        rotation = (
            wrap(math.atan2(lr[1], lr[0]) - math.atan2(pr[1], pr[0]))
            if distance > 0.5
            else math.nan
        )
        self.get_logger().info(
            f"LIO rel=({lr[0]:+.2f},{lr[1]:+.2f},{lr[2]:+.2f}) "
            f"PX4->FLU rel=({pr[0]:+.2f},{pr[1]:+.2f},{pr[2]:+.2f}) "
            f"error=({error[0]:+.2f},{error[1]:+.2f},{error[2]:+.2f}) "
            f"yaw LIO/PX4/error={ly:+.2f}/{py:+.2f}/{yaw_error:+.2f} "
            f"rotation={rotation:+.2f}"
        )
        self.csv.writerow(
            [
                self.get_clock().now().nanoseconds * 1e-9,
                *self.lio,
                *self.px4,
                *error,
                yaw_error,
                wrap(-self.px4_zero[3] - self.lio_zero[3]),
                rotation,
            ]
        )
        self.file.flush()

    def destroy_node(self):
        self.file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = FrameCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
