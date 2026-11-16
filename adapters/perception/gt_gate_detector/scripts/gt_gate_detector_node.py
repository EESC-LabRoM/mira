#!/usr/bin/env python3
import math
from collections import deque

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from gt_gate_detector.model import Config, Detector, Gate
from imav_arena.airframe import lidar_body_band_deg
from imav_msgs.msg import GatePose


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class GtGateDetector(Node):
    def __init__(self):
        super().__init__("gt_gate_detector")

        self.declare_parameter("survey", "")
        self.declare_parameter("odom_topic", "/odometry")
        self.declare_parameter("vision_topic", "/gate_pose")
        self.declare_parameter("local_survey", False)
        self.declare_parameter("lidar_topic", "/gate_pose_lidar")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("sigma_xyz", [0.02, 0.02, 0.03])
        self.declare_parameter("latency_ms", 35.0)
        self.declare_parameter("dropout_rate", 0.0)
        self.declare_parameter("outlier_rate", 0.0)
        self.declare_parameter("outlier_sigma", 0.4)
        self.declare_parameter("min_range", 1.0)
        self.declare_parameter("max_range", 4.0)

        band_down, band_up = lidar_body_band_deg()
        self.declare_parameter("fov_down_deg", band_down)
        self.declare_parameter("fov_up_deg", band_up)
        self.declare_parameter("fov_azimuth_deg", 45.0)
        self.declare_parameter("seed", 0)

        g = self.get_parameter
        cfg = Config(
            sigma_xyz=g("sigma_xyz").value,
            latency_s=g("latency_ms").value / 1000.0,
            dropout_rate=g("dropout_rate").value,
            outlier_rate=g("outlier_rate").value,
            outlier_sigma=g("outlier_sigma").value,
            min_range=g("min_range").value,
            max_range=g("max_range").value,
            fov_down_deg=g("fov_down_deg").value,
            fov_up_deg=g("fov_up_deg").value,
            fov_azimuth_deg=g("fov_azimuth_deg").value,
            seed=g("seed").value,
        )
        with open(g("survey").value) as f:
            survey = yaml.safe_load(f)
        origin = survey["origin"] if g("local_survey").value else (0.0, 0.0, 0.0)
        gates = [
            Gate(
                x["element_id"],
                [p - o for p, o in zip(x["plane_point"], origin)],
            )
            for x in survey["gates"]
        ]
        self.det = Detector(gates, cfg)
        self.cfg = cfg
        self.frame_id = g("frame_id").value

        self.vision_pub = self.create_publisher(
            GatePose, g("vision_topic").value, 20
        )
        self.lidar_pub = self.create_publisher(
            GatePose, g("lidar_topic").value, 20
        )
        self.create_subscription(
            Odometry,
            g("odom_topic").value,
            self.on_odom,
            QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            ),
        )

        self.pose = None
        self.queue = deque()
        self.create_timer(1.0 / g("rate_hz").value, self.tick)
        self.create_timer(0.002, self.flush)
        self.get_logger().info(
            f"gt_gate_detector: {len(gates)} gates, {g('rate_hz').value:.0f} Hz"
        )

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (
            (p.position.x, p.position.y, p.position.z),
            yaw_of(p.orientation),
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def message(self, element_id, body, stddev, confidence, capture):
        m = GatePose()
        m.header.stamp = rclpy.time.Time(seconds=capture).to_msg()
        m.header.frame_id = self.frame_id
        m.element_id = element_id
        m.position.x, m.position.y, m.position.z = [float(v) for v in body]
        m.position_stddev = [float(v) for v in stddev]
        m.confidence = float(confidence)
        return m

    def tick(self):
        if self.pose is None:
            return
        xyz, yaw = self.pose
        capture = self.now()
        release_at = capture + self.cfg.latency_s
        for eid, body, stddev, conf in self.det.vision(xyz, yaw):
            msg = self.message(eid, body, stddev, conf, capture)
            self.queue.append((release_at, msg))
        for eid, body, _, _ in self.det.lidar(xyz, yaw):
            self.lidar_pub.publish(
                self.message(eid, body, (0.0, 0.0, 0.0), 1.0, capture)
            )

    def flush(self):
        now = self.now()
        while self.queue and self.queue[0][0] <= now:
            self.vision_pub.publish(self.queue.popleft()[1])


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GtGateDetector()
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
