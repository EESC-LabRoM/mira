#!/usr/bin/env python3
import math
import os
import time
from collections import deque
from threading import Event

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray
from imav_msgs.msg import HotSpot
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

from hotspot_detector.model import (camera_mount, camera_rotation,
                                    cells_covered, decode, fov_matrix,
                                    interpolate_pose, lid_pose, overlay,
                                    project_to_plane, score_in)


SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
ODOM_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=50,
)
THERMAL_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


def image_msg(array, encoding, header):
    msg = Image()
    msg.header = header
    msg.height, msg.width = array.shape[:2]
    msg.encoding = encoding
    msg.step = int(array.strides[0])
    msg.data = array.tobytes()
    return msg


def deduplicate_lids(lids, distance):
    lids = sorted(lids, key=lambda lid: lid[2], reverse=True)
    unique = []
    for lid in lids:
        if all(
            np.linalg.norm(lid[3][:2] - kept[3][:2]) >= distance
            for kept in unique
        ):
            unique.append(lid)
    return unique


class HotspotDetector(Node):
    def __init__(self):
        super().__init__("hotspot_detector")

        self.declare_parameter("image_topic", "/down_camera/rect/image_rect")
        self.declare_parameter("camera_info_topic", "/down_camera/rect/camera_info")
        self.declare_parameter("odom_topic", "/odometry")
        self.declare_parameter("hotspot_topic", "/hotspot/detection")
        self.declare_parameter("boxes_topic", "/hotspot/boxes")
        self.declare_parameter("thermal_topic", "/thermal/image")
        self.declare_parameter("thermal_hfov_deg", 55.0)
        self.declare_parameter("thermal_vfov_deg", 35.0)
        self.declare_parameter("max_thermal_age_s", 0.6)
        self.declare_parameter("score_threshold", 5.0)
        self.declare_parameter("score_cells", 3)
        self.declare_parameter("settled_mps", 0.1)
        self.declare_parameter("lid_m", [0.55, 0.36])
        self.declare_parameter("lid_top_z_m", 0.0759)
        self.declare_parameter("max_pose_age_s", 0.15)
        self.declare_parameter("dedupe_distance_m", 0.25)
        self.declare_parameter(
            "calibration_file",
            os.path.join(
                get_package_share_directory("mira_description"),
                "calibration",
                "calibration_down_mira.yaml",
            ),
        )
        self.declare_parameter(
            "thermal_calibration_file",
            os.path.join(
                get_package_share_directory("mira_description"),
                "calibration",
                "calibration_thermal_mira.yaml",
            ),
        )
        share = get_package_share_directory("imav_bt")
        self.declare_parameter("sam3_engine", os.environ.get("IMAV_SAM3_ENGINE", ""))
        self.declare_parameter(
            "sam3_prompts_file", os.path.join(share, "config", "sam3_prompts.json")
        )
        self.declare_parameter("sam3_prompts", ["black box", "box"])
        self.declare_parameter("sam3_period_s", 1.0)
        self.declare_parameter("sam3_min_score", 0.35)
        self.declare_parameter("warmup_runs", 2)
        self.declare_parameter("min_memory_mb", 0)

        g = self.get_parameter
        self.threshold = float(g("score_threshold").value)
        self.score_cells = int(g("score_cells").value)
        self.settled_mps = float(g("settled_mps").value)
        self.lid_m = tuple(g("lid_m").value)
        self.lid_top_z = float(g("lid_top_z_m").value)
        self.max_pose_age = float(g("max_pose_age_s").value)
        self.dedupe_distance = float(g("dedupe_distance_m").value)
        self.max_thermal_age = float(g("max_thermal_age_s").value)
        self.cam_xyz, self.cam_rot = camera_mount(g("calibration_file").value)
        self.thermal_xyz, self.thermal_rot = camera_mount(
            g("thermal_calibration_file").value
        )
        self.thermal_fov = (float(g("thermal_hfov_deg").value),
                            float(g("thermal_vfov_deg").value))
        self.sam3_prompts = list(g("sam3_prompts").value)
        self.sam3_period = float(g("sam3_period_s").value)
        self.sam3_min_score = float(g("sam3_min_score").value)
        self.warmup_runs = max(1, int(g("warmup_runs").value))
        self.min_memory_mb = int(g("min_memory_mb").value)

        self.started = False
        self.shutdown_requested = Event()
        self.moving = True
        self.poses = deque(maxlen=200)
        self.world_frame = ""
        self.k = None
        self.k_thermal = None
        self.thermal = deque(maxlen=16)
        self.sam = self._load_sam3(str(g("sam3_engine").value),
                                   str(g("sam3_prompts_file").value))
        self.warmed = 0
        self.ready_service = None
        self.masks = []
        self.masks_at = 0.0

        self.pub = self.create_publisher(HotSpot, g("hotspot_topic").value, 10)
        self.boxes_pub = self.create_publisher(PoseArray, g("boxes_topic").value, 10)
        debug_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.debug_pub = self.create_publisher(Image, "~/debug", debug_qos)
        self.mask_pub = self.create_publisher(Image, "~/mask", debug_qos)
        self.label = f"thr {self.threshold:.1f}degC"
        self.image_group = MutuallyExclusiveCallbackGroup()
        self.io_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(
            Odometry, g("odom_topic").value, self.on_odom, ODOM_QOS,
            callback_group=self.io_group,
        )
        self.create_subscription(
            CameraInfo, g("camera_info_topic").value, self.on_info, SENSOR_QOS,
            callback_group=self.io_group,
        )
        self.create_subscription(
            Image, g("image_topic").value, self.on_image, SENSOR_QOS,
            callback_group=self.image_group,
        )
        self.create_subscription(
            Image, g("thermal_topic").value, self.on_thermal, THERMAL_QOS,
            callback_group=self.io_group,
        )
        self.create_service(
            Trigger, "~/start", self.on_start, callback_group=self.io_group
        )
        self.create_service(
            Trigger, "~/stop", self.on_stop, callback_group=self.io_group
        )
        self.create_service(
            Trigger, "~/shutdown", self.on_shutdown, callback_group=self.io_group
        )
        self.get_logger().info(
            f"hotspot_detector: idle until ~/start | {g('image_topic').value} + "
            f"{g('thermal_topic').value} -> {g('hotspot_topic').value} + "
            f"{g('boxes_topic').value}"
        )

    def on_ready(self, request, response):
        del request
        response.success = True
        response.message = "SAM3 warm"
        return response

    def on_start(self, request, response):
        del request
        self.masks = []
        self.masks_at = 0.0
        self.started = self.ready_service is not None and not self.shutdown_requested.is_set()
        response.success = self.started
        response.message = "detector running" if self.started else "SAM3 not warm"
        return response

    def on_stop(self, request, response):
        del request
        self.started = False
        self.masks = []
        response.success = True
        response.message = "detector idle"
        return response

    def on_shutdown(self, request, response):
        del request
        self.started = False
        self.shutdown_requested.set()
        response.success = True
        response.message = "detector shutdown requested"
        return response

    def _load_sam3(self, engine, prompts_file):
        if not engine or not os.path.exists(engine):
            self.get_logger().error(
                f"no SAM3 engine at {engine!r}; takeoff blocked. Pass "
                "sam3_engine:= or set IMAV_SAM3_ENGINE."
            )
            return None

        from imav_bt.sam3 import Sam3, TorchSam3

        sam = (
            TorchSam3(engine)
            if engine.endswith((".pt", ".safetensors"))
            else Sam3.from_files(engine, prompts_file)
        )
        self.get_logger().info(f"SAM3 loaded: {engine}; waiting for camera warm-up")
        return sam

    def _crate_masks(self, frame, now):
        if self.sam is None or self.moving:
            return []
        if self.masks and now - self.masks_at < self.sam3_period:
            return self.masks
        self.masks_at = now
        found = self.sam.detect(np.ascontiguousarray(frame[:, :, ::-1]),
                                self.sam3_prompts)
        self.masks = [
            m
            for m in (
                (d.mask > 0).astype(np.uint8) * 255
                for d in found
                if d.score >= self.sam3_min_score
            )
            if not (m[0].any() or m[-1].any() or m[:, 0].any() or m[:, -1].any())
        ]
        self.get_logger().info(
            f"SAM3: {len(self.masks)} crates from {self.sam3_prompts}",
            throttle_duration_sec=5.0,
        )
        return self.masks

    def on_odom(self, msg):
        p = msg.pose.pose
        v = msg.twist.twist.linear
        self.world_frame = msg.header.frame_id
        speed = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
        self.moving = speed > self.settled_mps
        if self.moving:
            self.masks = []
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.poses.append((
            stamp,
            np.array([p.position.x, p.position.y, p.position.z]),
            np.array([p.orientation.x, p.orientation.y, p.orientation.z,
                      p.orientation.w]),
            speed,
        ))

    def on_info(self, msg):
        self.k = np.array(msg.k, float).reshape(3, 3)

    def on_thermal(self, msg):
        frame = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        self.k_thermal = fov_matrix(frame.shape, *self.thermal_fov)
        self.thermal.append(
            (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, frame)
        )

    def _thermal_field(self, stamp):
        """The array frame closest to the image, or None if the array is quiet."""
        nearest = min(self.thermal, key=lambda item: abs(item[0] - stamp), default=None)
        if nearest is None or abs(nearest[0] - stamp) > self.max_thermal_age:
            return None
        return nearest[1]

    def on_image(self, msg):
        if self.shutdown_requested.is_set():
            return
        if self.ready_service is not None and not self.started:
            return
        if self.sam is None or self.k is None or not self.poses:
            return
        frame = decode(msg.data, msg.height, msg.width, msg.encoding)
        if self.warmed < self.warmup_runs:
            started = time.perf_counter()
            self.sam.detect(np.ascontiguousarray(frame[:, :, ::-1]),
                            self.sam3_prompts)
            self.warmed += 1
            self.get_logger().info(
                f"SAM3 warm-up {self.warmed}/{self.warmup_runs}: "
                f"{time.perf_counter() - started:.3f}s"
            )
            if self.warmed == self.warmup_runs:
                with open("/proc/meminfo") as stream:
                    available = next(
                        int(line.split()[1]) // 1024
                        for line in stream
                        if line.startswith("MemAvailable:")
                    )
                if available < self.min_memory_mb:
                    self.get_logger().error(
                        f"SAM3 warm but only {available} MiB available; "
                        f"requires {self.min_memory_mb} MiB; takeoff blocked"
                    )
                    return
                self.ready_service = self.create_service(
                    Trigger, "~/ready", self.on_ready, callback_group=self.io_group
                )
                self.get_logger().info(
                    f"hotspot detector ready; inference inactive; "
                    f"{available} MiB available"
                )
            return
        if not self.started:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = interpolate_pose(self.poses, stamp, self.max_pose_age)
        if pose is None:
            self.get_logger().warning(
                "image has no synchronized odometry",
                throttle_duration_sec=2.0,
            )
            return
        pose_speed = min(self.poses, key=lambda item: abs(item[0] - stamp))[3]
        if pose_speed > self.settled_mps:
            self.masks = []
            return
        field = self._thermal_field(stamp)
        if field is None:
            self.get_logger().warning(
                "image has no thermal frame", throttle_duration_sec=2.0
            )
            return
        drone_xyz, body, pose_age = pose
        rotation = camera_rotation(body, self.cam_rot)
        origin = drone_xyz + body @ self.cam_xyz
        thermal_rotation = camera_rotation(body, self.thermal_rot)
        thermal_origin = drone_xyz + body @ self.thermal_xyz
        now = self.get_clock().now().nanoseconds * 1e-9

        covered = np.zeros(field.shape, np.uint8)
        lids = []
        for crate in self._crate_masks(frame, now):
            estimate = lid_pose(crate, self.k, self.lid_m)
            if estimate is None:
                continue
            corners, camera_xyz = estimate
            point = project_to_plane(
                corners.mean(axis=0), self.k, origin, rotation, self.lid_top_z
            )
            if point is None:
                continue
            world = [
                project_to_plane(corner, self.k, origin, rotation, self.lid_top_z)
                for corner in corners
            ]
            if any(corner is None for corner in world):
                continue
            cells = cells_covered(
                world, self.k_thermal, thermal_origin, thermal_rotation, field.shape
            )
            covered |= cells
            pnp_point = origin + rotation @ camera_xyz
            lids.append((
                corners,
                camera_xyz,
                score_in(field, cells, self.score_cells),
                point,
                np.linalg.norm(point - pnp_point),
            ))
        lids = deduplicate_lids(lids, self.dedupe_distance)

        best = 0 if lids else None
        label = (
            f"{self.label}  max {field.max():.1f}  med {np.median(field):.1f}"
            f"  pose {pose_age * 1000.0:.0f}ms"
        )
        if best is not None:
            point = lids[best][3]
            label += (
                f"  odom ({point[0]:.2f},{point[1]:.2f},{point[2]:.2f})"
                f"  pnp d={lids[best][4]:.2f}m"
            )
        self.publish_debug(
            msg.header, frame, covered,
            [(corners, score) for corners, _, score, _, _ in lids],
            best, label,
        )
        if not lids:
            return

        points = [point for _, _, _, point, _ in lids]

        boxes = PoseArray()
        boxes.header.stamp = msg.header.stamp
        boxes.header.frame_id = self.world_frame
        for point in points:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = point
            pose.orientation.w = 1.0
            boxes.poses.append(pose)
        self.boxes_pub.publish(boxes)

        out = HotSpot()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.world_frame
        out.position.x, out.position.y, out.position.z = points[best]
        out.confidence = float(min(1.0, lids[best][2] / max(self.threshold, 1e-9)))
        out.source = HotSpot.SOURCE_THERMAL
        self.pub.publish(out)

    def publish_debug(self, header, frame, covered, lids, best, label=None):
        if self.mask_pub.get_subscription_count() > 0:
            self.mask_pub.publish(image_msg(covered, "mono8", header))
        if self.debug_pub.get_subscription_count() > 0:
            rgb = np.ascontiguousarray(
                overlay(frame, label or self.label, lids, best)[:, :, ::-1]
            )
            self.debug_pub.publish(image_msg(rgb, "rgb8", header))


def main(args=None):
    rclpy.init(args=args)
    node = HotspotDetector()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.shutdown_requested.is_set():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if rclpy.ok():
            node.get_logger().info("hotspot detector exiting")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
