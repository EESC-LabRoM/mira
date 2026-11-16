#!/usr/bin/env python3
import math

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from imav_bt.traj_gen.corrector import Corrector
from imav_msgs.msg import GatePose, WaypointOffset


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class WaypointCorrector(Node):
    def __init__(self):
        super().__init__("waypoint_corrector")

        self.declare_parameter("survey", "")
        self.declare_parameter("local_survey", False)
        self.declare_parameter("odom_topic", "/odometry")
        self.declare_parameter("detection_topic", "/gate_pose")
        self.declare_parameter("offset_topic", "/waypoint_offset")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("outlier_gate_m", 0.30)
        self.declare_parameter("clamp_m", 0.30)
        self.declare_parameter("tau_s", 1.0)
        self.declare_parameter("stale_after_s", 0.5)
        self.declare_parameter("min_change_m", 0.002)
        self.declare_parameter("heartbeat_s", 1.0)

        g = self.get_parameter
        with open(g("survey").value) as f:
            survey = yaml.safe_load(f)
        origin = survey["origin"] if g("local_survey").value else (0.0, 0.0, 0.0)
        gates = {
            x["element_id"]: tuple(p - o for p, o in zip(x["plane_point"], origin))
            for x in survey["gates"]
        }
        self.corrector = Corrector(
            gates,
            outlier_gate=g("outlier_gate_m").value,
            clamp=g("clamp_m").value,
            tau=g("tau_s").value,
            stale_after=g("stale_after_s").value,
        )

        self.min_change = g("min_change_m").value
        self.heartbeat = g("heartbeat_s").value
        self._sent = {}
        self.pub = self.create_publisher(
            WaypointOffset, g("offset_topic").value, 20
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
        self.create_subscription(
            GatePose, g("detection_topic").value, self.on_detection, 50
        )
        self.create_timer(1.0 / g("rate_hz").value, self.tick)
        self.get_logger().info(
            f"waypoint_corrector: {len(gates)} gates, outlier gate "
            f"{g('outlier_gate_m').value:.2f} m, clamp {g('clamp_m').value:.2f} m"
        )

    def on_odom(self, msg):
        p = msg.pose.pose
        self.corrector.push_pose(
            stamp_s(msg.header),
            (p.position.x, p.position.y, p.position.z),
            yaw_of(p.orientation),
        )

    def on_detection(self, msg):
        why = self.corrector.update(
            msg.element_id,
            stamp_s(msg.header),
            (msg.position.x, msg.position.y, msg.position.z),
        )
        if why:
            self.get_logger().debug(f"{msg.element_id}: {why}")

    def tick(self):
        now = self.get_clock().now()
        self.corrector.tick(now.nanoseconds * 1e-9)
        now_s = now.nanoseconds * 1e-9
        for element_id, st in self.corrector.state.items():
            if not st.accepted:
                continue
            if not self._worth_sending(element_id, st, now_s):
                continue
            self._sent[element_id] = (st.offset, st.frozen, now_s)
            m = WaypointOffset()
            m.header.stamp = now.to_msg()
            m.header.frame_id = "odom"
            m.element_id = element_id
            m.offset.x, m.offset.y, m.offset.z = st.offset
            m.frozen = st.frozen
            m.outlier_count = st.outliers
            self.pub.publish(m)

    def _worth_sending(self, element_id, st, now_s):
        last = self._sent.get(element_id)
        if last is None:
            return True
        offset, frozen, when = last
        if frozen != st.frozen or now_s - when >= self.heartbeat:
            return True
        return (
            max(abs(st.offset[i] - offset[i]) for i in range(3))
            >= self.min_change
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WaypointCorrector()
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
