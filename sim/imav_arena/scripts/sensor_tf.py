#!/usr/bin/env python3
"""Static sensor extrinsics for SITL, from config/airframe.yaml.

Simulation only. The aircraft publishes its own calibrated extrinsics (#19).
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from imav_arena.airframe import (
    camera_mount,
    gripper_mount,
    gripper_probe_m,
    lidar_mount_pitch_deg,
    lidar_mount_rpy_deg,
    lidar_origin_m,
)

# gz camera looks down +X; ROS optical frames look down +Z.
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)


def quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def transform(stamp, parent, child, xyz, rpy):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
        float(v) for v in xyz
    )
    (
        t.transform.rotation.x,
        t.transform.rotation.y,
        t.transform.rotation.z,
        t.transform.rotation.w,
    ) = quaternion(*rpy)
    return t


class SensorTf(Node):
    def __init__(self):
        super().__init__("sensor_tf")
        stamp = self.get_clock().now().to_msg()
        front_xyz, front_rpy = camera_mount("front")
        down_xyz, down_rpy = camera_mount("down")
        edges = [
            (
                "base_link",
                "lidar_link",
                lidar_origin_m(),
                tuple(math.radians(v) for v in lidar_mount_rpy_deg()),
            ),
            (
                "base_link",
                "front_camera_link",
                front_xyz,
                [math.radians(a) for a in front_rpy],
            ),
            (
                "base_link",
                "down_camera_link",
                down_xyz,
                [math.radians(a) for a in down_rpy],
            ),
            (
                "front_camera_link",
                "front_camera_optical_frame",
                (0.0, 0.0, 0.0),
                OPTICAL_RPY,
            ),
            (
                "down_camera_link",
                "down_camera_optical_frame",
                (0.0, 0.0, 0.0),
                OPTICAL_RPY,
            ),
            (
                "base_link",
                "gripper_tip",
                gripper_mount(),
                (0.0, 0.0, 0.0),
            ),
            (
                "gripper_tip",
                "contact_point",
                (gripper_probe_m(), 0.0, 0.0),
                (0.0, 0.0, 0.0),
            ),
        ]
        StaticTransformBroadcaster(self).sendTransform(
            [transform(stamp, *edge) for edge in edges]
        )
        self.get_logger().info(
            f"sensor_tf: {len(edges)} static edges from base_link "
            f"(lidar {lidar_mount_pitch_deg():.0f} deg nose-down, "
            f"contact reach {gripper_mount()[0] + gripper_probe_m():.3f} m)"
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SensorTf()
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
