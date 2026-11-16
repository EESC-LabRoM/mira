#!/usr/bin/env python3
"""SAM3 copper-disc detector: publishes the disc hit nearest the surveyed disc."""
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener

from imav_bt import disc_align
from imav_bt.behaviors.announce import paint
from imav_bt.sam3 import Sam3, TorchSam3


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


class DiscDetector(Node):
    def __init__(self):
        super().__init__("disc_detector")
        share = get_package_share_directory("imav_bt")
        self.declare_parameter("engine", os.environ.get("IMAV_SAM3_ENGINE", ""))
        self.declare_parameter("prompts_file", os.path.join(share, "config", "sam3_prompts.json"))
        self.declare_parameter("prompts", ["brown circles", "circles"])
        self.declare_parameter("image_topic", "/front_camera/image")
        self.declare_parameter("camera_info_topic", "/front_camera/camera_info")
        self.declare_parameter("output_topic", "/sam3/target_disc")
        self.declare_parameter("camera_frame", "front_camera_optical_frame")
        self.declare_parameter("missions_file", os.path.join(share, "config", "missions.yaml"))
        self.declare_parameter("odom_topic", "/odometry")
        self.declare_parameter("max_pose_age_s", 0.15)
        self.declare_parameter("period_s", 1.0)
        self.declare_parameter("min_range_m", 0.15)
        self.declare_parameter("max_range_m", 3.0)
        self.declare_parameter("max_size_disagreement_m", 0.25)
        self.declare_parameter("match_tolerance_m", 0.25)

        self.declare_parameter("warmup_runs", 2)
        self.declare_parameter("min_memory_mb", 0)
        g = self.get_parameter
        with open(g("missions_file").value) as stream:
            mission = yaml.safe_load(stream)["missions"]["mission4"]
        self.target = tuple(float(v) for v in mission["disc_m"])
        self.diameter = float(mission["disc_diameter_m"])
        self.tolerance = float(g("match_tolerance_m").value)
        self.plane_x = self.target[0]
        self.prompts = list(g("prompts").value)
        self.camera_frame = g("camera_frame").value
        self.max_pose_age = float(g("max_pose_age_s").value)
        self.poses = deque(maxlen=200)
        self.period = float(g("period_s").value)
        self.bounds = (float(g("min_range_m").value), float(g("max_range_m").value))
        self.size_slack = float(g("max_size_disagreement_m").value)
        self.camera = None
        self.last = 0.0
        self.active = False
        self.warmup_runs = max(1, int(g("warmup_runs").value))
        self.warmed = 0
        self.ready_service = None
        self.min_memory_mb = int(g("min_memory_mb").value)

        engine = str(g("engine").value)
        reference = engine.endswith((".pt", ".safetensors"))
        self.sam = (
            TorchSam3(engine)
            if engine and os.path.exists(engine) and reference
            else Sam3.from_files(engine, g("prompts_file").value)
            if engine and os.path.exists(engine)
            else None
        )
        if self.sam is None:
            self.get_logger().error(
                paint(
                    "failed",
                    f"no SAM3 weights at {engine!r}; takeoff blocked. Build the Jetson engine"
                    " with jetson_kit/build_engine.py, or point engine:= at a reference"
                    " .safetensors/.pt checkpoint (or set IMAV_SAM3_ENGINE).",
                )
            )
        else:
            self.get_logger().info(paint("start", f"SAM3 loaded from {engine}; warming"))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PoseStamped, g("output_topic").value, 10)
        self.debug_pub = self.create_publisher(Image, "/sam3/debug_image", 1)
        self.create_service(Trigger, "/disc_detector/start", self.on_start)
        self.create_service(Trigger, "/disc_detector/stop", self.on_stop)
        self.create_subscription(Odometry, g("odom_topic").value, self.on_odom, ODOM_QOS)
        self.create_subscription(
            CameraInfo, g("camera_info_topic").value, self.on_camera, SENSOR_QOS
        )
        self.create_subscription(
            Image, g("image_topic").value, self.on_image, SENSOR_QOS,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.get_logger().info(
            f"disc_detector: prompts {self.prompts} on {g('image_topic').value},"
            f" target disc {tuple(round(v, 3) for v in self.target)}"
        )

    def on_ready(self, request, response):
        del request
        response.success = True
        response.message = "SAM3 warm"
        return response

    def on_start(self, request, response):
        del request
        self.last = float("-inf")
        self.active = self.ready_service is not None
        response.success = self.active
        response.message = "disc inference active" if self.active else "SAM3 not warm"
        self.get_logger().info(
            paint("start" if self.active else "failed", response.message)
        )
        return response

    def on_stop(self, request, response):
        del request
        self.active = False
        response.success = True
        response.message = "disc inference inactive"
        self.get_logger().info(paint("stopped", response.message))
        return response

    def on_odom(self, msg):
        self.poses.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, msg))

    def on_camera(self, msg):
        self.camera = (
            np.array(msg.k, dtype=np.float64).reshape(3, 3),
            np.array(msg.d, dtype=np.float64),
        )

    def _rgb(self, msg):
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warn(
                f"skip frame: encoding {msg.encoding!r} is not rgb8/bgr8",
                throttle_duration_sec=2.0,
            )
            return None
        image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[
            :, : msg.width * 3
        ].reshape(msg.height, msg.width, 3)
        return image if msg.encoding == "rgb8" else image[:, :, ::-1].copy()

    def _point(self, xyz, frame, stamp):
        point = PointStamped()
        point.header.frame_id = frame
        point.header.stamp = stamp
        point.point.x, point.point.y, point.point.z = (float(v) for v in xyz)
        return point

    def _debug(self, msg, rgb, detections, status="SAM3 active"):
        if not self.debug_pub.get_subscription_count():
            return
        import cv2

        debug = rgb.copy()
        for detection in detections:
            debug[detection.mask] = debug[detection.mask] // 2 + (0, 80, 80)
            x1, y1, x2, y2 = (int(v) for v in detection.box)
            cv2.rectangle(debug, (x1, y1), (x2, y2), (255, 255, 0), 2)
        cv2.putText(debug, status, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 255, 0), 2, cv2.LINE_AA)
        output = Image()
        output.header = msg.header
        output.height, output.width = debug.shape[:2]
        output.encoding = "rgb8"
        output.step = output.width * 3
        output.data = debug.tobytes()
        self.debug_pub.publish(output)

    def on_image(self, msg):
        if self.sam is None or self.camera is None:
            return
        if self.warmed >= self.warmup_runs and self.ready_service is None:
            return
        if self.ready_service is not None and not self.active:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.warmed >= self.warmup_runs and now - self.last < self.period:
            return
        self.last = now
        rgb = self._rgb(msg)
        if rgb is None:
            return
        started = time.perf_counter()
        detections = self.sam.detect(rgb, self.prompts)
        if self.warmed < self.warmup_runs:
            self.warmed += 1
            self.get_logger().info(
                paint(
                    "start",
                    f"SAM3 warm-up {self.warmed}/{self.warmup_runs}:"
                    f" {time.perf_counter() - started:.3f}s",
                )
            )
            self._debug(
                msg,
                rgb,
                detections,
                status=f"SAM3 warming {self.warmed}/{self.warmup_runs}",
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
                        paint(
                            "failed",
                            f"SAM3 warm but only {available} MiB available;"
                            f" requires {self.min_memory_mb} MiB",
                        )
                    )
                    return
                self.ready_service = self.create_service(
                    Trigger, "/disc_detector/ready", self.on_ready
                )
                self.get_logger().info(
                    paint(
                        "done",
                        f"SAM3 ready; inference inactive; {available} MiB available",
                    )
                )
            return
        found = disc_align.candidates(detections, *self.camera, self.diameter)
        if not found:
            self._debug(msg, rgb, detections)
            self.get_logger().info("drop frame: no disc masks", throttle_duration_sec=2.0)
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        age, odom = min(((abs(t - stamp), o) for t, o in list(self.poses)), default=(math.inf, None), key=lambda p: p[0])
        if age > self.max_pose_age or not self.tf_buffer.can_transform("base_link", self.camera_frame, Time()):
            self.get_logger().warn(
                f"drop frame: odometry {age:.2f} s from the image or no base_link <- {self.camera_frame}",
                throttle_duration_sec=2.0,
            )
            return
        mount = self.tf_buffer.lookup_transform("base_link", self.camera_frame, Time())
        body = TransformStamped()
        p = odom.pose.pose.position
        body.transform.translation.x, body.transform.translation.y, body.transform.translation.z = p.x, p.y, p.z
        body.transform.rotation = odom.pose.pose.orientation

        def to_odom(xyz):
            q = do_transform_point(do_transform_point(self._point(xyz, self.camera_frame, msg.header.stamp), mount), body).point
            return (q.x, q.y, q.z)

        origin = to_odom((0.0, 0.0, 0.0))
        discs, dropped = [], []
        for ray, size_range, _ in found:
            tip = to_odom(ray)
            direction = tuple(t - o for t, o in zip(tip, origin))
            point = disc_align.plane_intersection(origin, direction, self.plane_x)
            if point is None:
                dropped.append("ray misses the disc plane")
                continue
            distance = math.dist(point, origin)
            error = disc_align.survey_error(point, self.target)
            if not self.bounds[0] <= distance <= self.bounds[1]:
                dropped.append(f"plane hit at {distance:.2f} m is out of range")
            elif abs(distance - size_range) > self.size_slack:
                dropped.append(
                    f"mask size implies {size_range:.2f} m, plane says {distance:.2f} m"
                )
            elif error > self.tolerance:
                dropped.append(f"plane hit is {error:.2f} m off the target disc")
            else:
                discs.append((error, point, distance))
        if not discs:
            self._debug(msg, rgb, detections)
            self.get_logger().info(
                "drop frame: " + "; ".join(dropped), throttle_duration_sec=2.0
            )
            return
        error, best, distance = min(discs)

        message = PoseStamped()
        message.header.stamp = msg.header.stamp
        message.header.frame_id = odom.header.frame_id
        message.pose.position.x, message.pose.position.y, message.pose.position.z = best
        message.pose.orientation.w = 1.0
        self.pub.publish(message)
        self._debug(msg, rgb, detections)
        self.get_logger().info(
            f"PUBLISH target disc: {len(discs)}/{len(found)} masks kept, disc"
            f" ({best[0]:.3f}, {best[1]:.3f}, {best[2]:.3f}) {odom.header.frame_id} at"
            f" {distance:.3f} m on the surveyed plane x={self.plane_x:.3f},"
            f" {error:.3f} m from the surveyed target",
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = DiscDetector()
    rclpy.spin(node, MultiThreadedExecutor())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
