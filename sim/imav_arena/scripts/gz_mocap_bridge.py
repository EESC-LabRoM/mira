#!/usr/bin/env python3
"""Gazebo ground truth as PX4 visual odometry: OptiTrack's stand-in in SITL (#66).

EKF parameters are set by px4_sitl.launch.py.
"""
import math
import subprocess
import threading

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import VehicleLocalPosition, VehicleOdometry

NAN = float("nan")


def enu_to_ned(x, y, z):
    return y, x, -z


def enu_to_ned_quaternion(qw, qx, qy, qz):
    """Gazebo FLU in ENU to PX4 FRD in NED."""
    r2 = math.sqrt(2.0) / 2.0
    return (
        r2 * (qw + qz),
        r2 * (qx + qy),
        r2 * (qx - qy),
        r2 * (qw - qz),
    )

def flu_to_frd_quaternion(qw, qx, qy, qz):
    return qw, qx, -qy, -qz


class GzMocapBridge(Node):
    def __init__(self):
        super().__init__("gz_mocap_bridge")

        self.declare_parameter("world", "arena_world")
        self.declare_parameter("model", "x500_raptor_0")
        self.declare_parameter("base_link_offset_m", 0.24)
        self.declare_parameter("local_flu", False)
        # Ground truth, so trusted like the mocap it stands in for.
        self.declare_parameter("position_variance", 1e-4)

        self.world = self.get_parameter("world").value
        self.model = self.get_parameter("model").value
        self.offset = float(self.get_parameter("base_link_offset_m").value)
        self.local_flu = self.get_parameter("local_flu").value
        self.origin = None
        variance = float(self.get_parameter("position_variance").value)
        self.variance = variance

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(
            VehicleOdometry, "/fmu/in/vehicle_visual_odometry", px4_qos)
        # EKF2 discards EV samples whose stamp does not advance, and both the
        # ROS clock and extrapolating between PX4 samples can repeat a value.
        self.px4_us = None
        self.px4_at = 0.0
        self.last_us = 0
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self._on_px4_clock,
            px4_qos,
        )

        self.samples = 0
        self.stop = threading.Event()
        self.reader = threading.Thread(target=self._read_gz, daemon=True)
        self.reader.start()
        self.create_timer(5.0, self._report)

        self.get_logger().info(
            f"gz_mocap_bridge: {self.world}/{self.model} -> "
            f"/fmu/in/vehicle_visual_odometry, base_link +{self.offset:.3f} m")

    def _now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _on_px4_clock(self, msg):
        self.px4_us = int(msg.timestamp)
        self.px4_at = self._now_us()

    def _stamp(self):
        if self.px4_us is None:
            stamp = self._now_us()
        else:
            stamp = self.px4_us + (self._now_us() - self.px4_at)
        self.last_us = max(stamp, self.last_us + 1)
        return self.last_us

    def _read_gz(self):
        """Stream poses from `gz topic -e`; gz-transport has no Python binding."""
        topic = f"/world/{self.world}/dynamic_pose/info"
        proc = subprocess.Popen(["gz", "topic", "-e", "-t", topic],
                                stdout=subprocess.PIPE, text=True, bufsize=1)
        want, block = f'name: "{self.model}"', []
        collecting = False
        for line in proc.stdout:
            if self.stop.is_set():
                break
            if want in line:
                collecting, block = True, []
                continue
            if collecting:
                block.append(line)
                if len(block) > 14:
                    self._emit("".join(block))
                    collecting = False
        proc.terminate()

    def _emit(self, block):
        import re
        p = re.search(r'position \{\s*'
                      r'(?:x: ([-\d.e+]+)\s*)?(?:y: ([-\d.e+]+)\s*)?(?:z: ([-\d.e+]+)\s*)?\}',
                      block)
        q = re.search(r'orientation \{\s*'
                      r'(?:x: ([-\d.e+]+)\s*)?(?:y: ([-\d.e+]+)\s*)?'
                      r'(?:z: ([-\d.e+]+)\s*)?(?:w: ([-\d.e+]+)\s*)?\}',
                      block)
        if not p or not q:
            return
        # gz omits zero-valued fields, so a missing group is 0.0, not an error.
        px, py, pz = (float(v) if v else 0.0 for v in p.groups())
        qx, qy, qz = (float(v) if v else 0.0 for v in q.groups()[:3])
        qw = float(q.group(4)) if q.group(4) else 1.0

        if self.local_flu:
            if self.origin is None:
                self.origin = px, py
            position = (
                px - self.origin[0],
                self.origin[1] - py,
                -pz - self.offset,
            )
            quaternion = flu_to_frd_quaternion(qw, qx, qy, qz)
            pose_frame = VehicleOdometry.POSE_FRAME_FRD
        else:
            position = enu_to_ned(px, py, pz + self.offset)
            quaternion = enu_to_ned_quaternion(qw, qx, qy, qz)
            pose_frame = VehicleOdometry.POSE_FRAME_NED

        msg = VehicleOdometry()
        stamp = self._stamp()
        msg.timestamp = stamp
        msg.timestamp_sample = stamp
        msg.pose_frame = pose_frame
        msg.position = [float(v) for v in position]
        msg.q = [float(v) for v in quaternion]
        msg.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        msg.velocity = [NAN, NAN, NAN]
        msg.angular_velocity = [NAN, NAN, NAN]
        msg.position_variance = [self.variance] * 3
        msg.orientation_variance = [self.variance] * 3
        msg.velocity_variance = [NAN, NAN, NAN]
        self.pub.publish(msg)
        self.samples += 1

    def _report(self):
        if self.samples == 0:
            self.get_logger().warn(
                f"no ground-truth poses for {self.model} yet; is the model name right?")
        else:
            self.get_logger().info(f"{self.samples} poses forwarded")

    def destroy_node(self):
        self.stop.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GzMocapBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
