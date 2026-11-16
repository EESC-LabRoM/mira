#!/usr/bin/env python3
import math

import rclpy
from px4_msgs.msg import TrajectorySetpoint, VehicleStatus
from quadrotor_msgs.msg import PositionCommand
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

NAN = float("nan")


def wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi

def to_ned(x, y, z, local_flu=False):
    return (x, -y, -z) if local_flu else (y, x, -z)


def yaw_to_ned(yaw, local_flu=False):
    return wrap_pi(-yaw if local_flu else math.pi / 2.0 - yaw)


class PosCmdToRaptor(Node):
    def __init__(self):
        super().__init__("pos_cmd_to_raptor")

        self.declare_parameter("pos_cmd_topic", "/drone_0_planning/pos_cmd")
        self.declare_parameter(
            "out_topic", "/fmu/in/trajectory_setpoint_raptor"
        )
        self.declare_parameter("local_flu", False)
        pos_cmd_topic = self.get_parameter("pos_cmd_topic").value
        out_topic = self.get_parameter("out_topic").value
        self.local_flu = self.get_parameter("local_flu").value
        self.offboard = False

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub = self.create_publisher(
            TrajectorySetpoint, out_topic, px4_qos
        )
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status", self.on_status, px4_qos
        )
        self.create_subscription(
            PositionCommand, pos_cmd_topic, self.on_pos_cmd, 50
        )
        convention = "local FLU" if self.local_flu else "ENU"
        self.get_logger().info(
            f"pos_cmd_to_raptor: {pos_cmd_topic} -> {out_topic}, {convention} -> NED"
        )

    def on_status(self, status: VehicleStatus):
        self.offboard = (
            status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

    def on_pos_cmd(self, cmd: PositionCommand):
        if not self.offboard:
            return
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = [
            float(value)
            for value in to_ned(
                cmd.position.x, cmd.position.y, cmd.position.z, self.local_flu
            )
        ]
        msg.velocity = [
            float(value)
            for value in to_ned(
                cmd.velocity.x, cmd.velocity.y, cmd.velocity.z, self.local_flu
            )
        ]
        msg.acceleration = [NAN, NAN, NAN]
        msg.jerk = [NAN, NAN, NAN]
        msg.yaw = float(yaw_to_ned(cmd.yaw, self.local_flu))
        msg.yawspeed = NAN
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PosCmdToRaptor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
