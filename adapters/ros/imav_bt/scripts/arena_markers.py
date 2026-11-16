#!/usr/bin/env python3
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import Marker, MarkerArray

from imav_bt.traj_gen.arena import arena_dir, load_world

COLORS = {
    "red": (0.9, 0.1, 0.1),
    "blue": (0.1, 0.2, 0.9),
    "wind": (0.1, 0.2, 0.9),
    "aruco": (0.9, 0.9, 0.9),
    "ground": (0.35, 0.35, 0.35),
    "land": (0.35, 0.35, 0.35),
}


def point(position):
    return Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))


class ArenaMarkers(Node):
    """The arena as surveyed, and the simulator geometry when there is any."""

    def __init__(self):
        super().__init__("arena_markers")
        share = get_package_share_directory("imav_bt")
        self.declare_parameter("world_file", "arena.sdf")
        self.declare_parameter("config", os.path.join(share, "config", "arena.yaml"))
        with open(self.get_parameter("config").value) as stream:
            arena = yaml.safe_load(stream)
        self.frame = arena["frame_id"]
        self.anchors = list((arena.get("anchors") or {}).items())
        world_file = self.get_parameter("world_file").value
        simulated = os.path.isfile(os.path.join(arena_dir(), world_file or "."))
        self.world = load_world(world_file=world_file) if simulated else []
        self.get_logger().info(
            f"arena_markers: {len(self.anchors)} anchors, "
            f"{'world ' + world_file if simulated else 'no world mesh'}"
        )
        self.pub = self.create_publisher(
            MarkerArray,
            "/arena/markers",
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.publish()

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        markers = []
        for index, (name, kind, centre, rotation, size) in enumerate(self.world):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = self.frame, stamp
            marker.ns, marker.id, marker.action = "arena", index, Marker.ADD
            marker.type = Marker.CUBE if kind == "box" else Marker.CYLINDER
            marker.pose.position = point(centre)
            (
                marker.pose.orientation.x,
                marker.pose.orientation.y,
                marker.pose.orientation.z,
                marker.pose.orientation.w,
            ) = Rotation.from_matrix(rotation).as_quat()
            marker.scale.x, marker.scale.y, marker.scale.z = (
                size if kind == "box" else (size[0] * 2, size[0] * 2, size[1])
            )
            marker.color.a = 0.65
            marker.color.r, marker.color.g, marker.color.b = next(
                (rgb for key, rgb in COLORS.items() if key in name), (0.15, 0.35, 0.85)
            )
            markers.append(marker)

        for index, (name, position) in enumerate(self.anchors):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = self.frame, stamp
            marker.ns, marker.id, marker.action = "anchor", index, Marker.ADD
            marker.type = Marker.SPHERE
            marker.pose.position = point(position)
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.12
            marker.color.r, marker.color.g, marker.color.b = 0.2, 0.8, 0.4
            marker.color.a = 0.9
            markers.append(marker)

            label = Marker()
            label.header.frame_id, label.header.stamp = self.frame, stamp
            label.ns, label.id, label.action = "anchor_label", index, Marker.ADD
            label.type = Marker.TEXT_VIEW_FACING
            label.text = name
            label.pose.position = point(position)
            label.pose.position.z += 0.15
            label.pose.orientation.w = 1.0
            label.scale.z = 0.12
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            markers.append(label)
        self.pub.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = ArenaMarkers()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
