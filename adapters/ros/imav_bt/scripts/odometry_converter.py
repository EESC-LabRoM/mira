#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation as R
from tf2_ros import TransformBroadcaster


class VehicleOdomConverter(Node):
    def __init__(self):
        super().__init__("vehicle_odom_converter")

        self.declare_parameter("world_frame", "odom")
        self.declare_parameter("body_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("odom_topic", "/odometry")
        self.declare_parameter("local_flu", False)

        self.world_frame = (
            self.get_parameter("world_frame")
            .get_parameter_value()
            .string_value
        )
        self.body_frame = (
            self.get_parameter("body_frame")
            .get_parameter_value()
            .string_value
        )
        self.publish_tf = (
            self.get_parameter("publish_tf").get_parameter_value().bool_value
        )
        self.local_flu = self.get_parameter("local_flu").value

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.sub = self.create_subscription(
            VehicleOdometry,
            "/fmu/out/vehicle_odometry",
            self.callback,
            qos,
        )

        self.pub = self.create_publisher(
            Odometry,
            self.get_parameter("odom_topic").value,
            qos,
        )

        self.tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_tf else None
        )
        self.get_logger().info("VehicleOdometry -> Odometry converter started")

    def callback(self, msg: VehicleOdometry):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.world_frame
        odom.child_frame_id = self.body_frame

        if self.local_flu:
            x = msg.position[0]
            y = -msg.position[1]
            transform = np.diag([1.0, -1.0, -1.0])
        else:
            x = msg.position[1]
            y = msg.position[0]
            transform = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
        z = -msg.position[2]

        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.position.z = float(z)

        q = msg.q
        rot_ned = R.from_quat([q[1], q[2], q[3], q[0]])
        body_flu_from_frd = np.diag([1.0, -1.0, -1.0])
        rot_ros = R.from_matrix(
            transform @ rot_ned.as_matrix() @ body_flu_from_frd
        )
        q_ros = rot_ros.as_quat()

        odom.pose.pose.orientation = Quaternion(
            x=float(q_ros[0]),
            y=float(q_ros[1]),
            z=float(q_ros[2]),
            w=float(q_ros[3]),
        )

        if self.local_flu:
            vx = msg.velocity[0]
            vy = -msg.velocity[1]
        else:
            vx = msg.velocity[1]
            vy = msg.velocity[0]
        vz = -msg.velocity[2]

        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.linear.z = float(vz)

        wx = msg.angular_velocity[0]
        wy = -msg.angular_velocity[1]
        wz = -msg.angular_velocity[2]

        odom.twist.twist.angular.x = float(wx)
        odom.twist.twist.angular.y = float(wy)
        odom.twist.twist.angular.z = float(wz)

        self.pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = odom.header.stamp
            tf_msg.header.frame_id = self.world_frame
            tf_msg.child_frame_id = self.body_frame
            tf_msg.transform.translation.x = float(x)
            tf_msg.transform.translation.y = float(y)
            tf_msg.transform.translation.z = float(z)
            tf_msg.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleOdomConverter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
