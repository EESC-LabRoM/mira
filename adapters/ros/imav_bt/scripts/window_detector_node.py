#!/usr/bin/env python3
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from imav_msgs.msg import GatePose
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from imav_bt.window_detector import (
    infer,
    load_config,
    session,
    solve_translation,
)


class WindowDetector(Node):
    def __init__(self):
        super().__init__("window_detector")
        default_model = os.path.join(
            get_package_share_directory("imav_bt"),
            "yolo",
            "arena_pose_3cls_trained.onnx",
        )
        self.declare_parameter("model", default_model)
        self.declare_parameter(
            "config_dir", os.path.join(get_package_share_directory("imav_bt"), "config")
        )
        self.declare_parameter("image_topic", "/front_camera/image")
        self.declare_parameter("camera_info_topic", "/front_camera/camera_info")
        self.declare_parameter("target_topic", "/traj_gen/target_gate")
        self.declare_parameter("output_topic", "/gate_pose")
        self.declare_parameter("marker_topic", "/window_pose_marker")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("confidence", 0.5)
        self.declare_parameter("keypoint_confidence", 0.5)
        self.declare_parameter("iou", 0.45)
        self.declare_parameter("min_range", 0.8)
        self.declare_parameter("max_range", 4.0)

        g = self.get_parameter
        config = load_config(g("config_dir").value)
        self.input_size = config["input_size"]
        self.window_sizes = config["window_sizes"]
        self.net = session(g("model").value, config["trt_cache_dir"])
        self.confidence = g("confidence").value
        self.keypoint_confidence = g("keypoint_confidence").value
        self.iou = g("iou").value
        self.base_frame = g("base_frame").value
        self.min_range = g("min_range").value
        self.max_range = g("max_range").value
        self.camera = None
        self.target = ""
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(GatePose, g("output_topic").value, 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, g("marker_topic").value, 10
        )
        self.create_subscription(
            CameraInfo,
            g("camera_info_topic").value,
            self.on_camera,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image, g("image_topic").value, self.on_image, qos_profile_sensor_data
        )
        self.create_subscription(String, g("target_topic").value, self.on_target, 10)
        self.get_logger().info(
            f"window_detector: {self.net.get_providers()[0]}, {g('model').value}"
        )

    def on_camera(self, msg):
        if self.camera is None:
            d0 = msg.d[0] if len(msg.d) else 0.0
            self.get_logger().info(
                f"camera_info in: fx={msg.k[0]:.1f} cx={msg.k[2]:.1f} d[0]={d0:.4f}"
                f" ({'rectified' if abs(d0) < 1e-6 else 'RAW distortion!'})"
            )
        self.camera = (msg.k, msg.d)

    def on_target(self, msg):
        target = msg.data if msg.data.startswith("win_") else ""
        if target != self.target:
            self.get_logger().info(f"target: {self.target!r} -> {target!r}")
        self.target = target

    def on_image(self, msg):
        if not self.target:
            self.get_logger().warn(
                f"skip frame: no target yet on {self.get_parameter('target_topic').value}",
                throttle_duration_sec=2.0,
            )
            return
        if self.camera is None:
            self.get_logger().warn(
                "skip frame: no camera_info yet", throttle_duration_sec=2.0
            )
            return
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warn(
                f"skip frame: encoding {msg.encoding!r} is not rgb8/bgr8",
                throttle_duration_sec=2.0,
            )
            return
        image = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.step
        )[:, : msg.width * 3]
        image = image.reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            image = image[:, :, ::-1].copy()
        detections = infer(self.net, image, self.input_size, self.confidence, self.iou)
        summary = ", ".join(f"cls{c}={s:.2f}" for c, s, _ in detections) or "none"
        self.get_logger().info(
            f"infer: {len(detections)} detection(s) [{summary}], target={self.target}",
            throttle_duration_sec=1.0,
        )
        for class_id, score, keypoints in sorted(
            detections, key=lambda detection: detection[1], reverse=True
        ):
            visibility = float(np.min(keypoints[:, 2]))
            if class_id != 0:
                self.get_logger().info(
                    f"  drop cls{class_id} ({score:.2f}): not blue_window (cls 0)",
                    throttle_duration_sec=1.0,
                )
                continue
            if visibility < self.keypoint_confidence:
                self.get_logger().info(
                    f"  drop cls0 ({score:.2f}): min keypoint vis {visibility:.2f}"
                    f" < keypoint_confidence {self.keypoint_confidence}",
                    throttle_duration_sec=1.0,
                )
                continue
            translation = solve_translation(
                0, keypoints[:, :2], *self.camera, self.window_sizes
            )
            if translation is None:
                self.get_logger().warn(
                    f"  drop cls0 ({score:.2f}): solvePnP failed / z<=0",
                    throttle_duration_sec=1.0,
                )
                continue
            if not self.min_range <= translation[2] <= self.max_range:
                self.get_logger().info(
                    f"  drop cls0 ({score:.2f}): range {translation[2]:.2f} m outside"
                    f" [{self.min_range}, {self.max_range}]",
                    throttle_duration_sec=1.0,
                )
                continue
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame, msg.header.frame_id, Time()
                ).transform
            except TransformException as error:
                self.get_logger().warn(
                    f"  drop cls0 ({score:.2f}): TF {self.base_frame} <- "
                    f"{msg.header.frame_id!r} unavailable: {error}",
                    throttle_duration_sec=2.0,
                )
                continue
            q = transform.rotation
            x, y, z = translation
            xx = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            xy = 2.0 * (q.x * q.y - q.z * q.w)
            xz = 2.0 * (q.x * q.z + q.y * q.w)
            yx = 2.0 * (q.x * q.y + q.z * q.w)
            yy = 1.0 - 2.0 * (q.x * q.x + q.z * q.z)
            yz = 2.0 * (q.y * q.z - q.x * q.w)
            zx = 2.0 * (q.x * q.z - q.y * q.w)
            zy = 2.0 * (q.y * q.z + q.x * q.w)
            zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
            position = (
                transform.translation.x + xx * x + xy * y + xz * z,
                transform.translation.y + yx * x + yy * y + yz * z,
                transform.translation.z + zx * x + zy * y + zz * z,
            )
            sigma = max(0.02, (1.0 - visibility) * 0.1)
            message = GatePose()
            message.header = msg.header
            message.header.frame_id = self.base_frame
            message.element_id = self.target
            message.position.x, message.position.y, message.position.z = position
            message.position_stddev = [sigma, sigma, 2.0 * sigma]
            message.confidence = visibility
            self.pub.publish(message)
            self.get_logger().info(
                f"PUBLISH {self.target} ({score:.2f}): range={translation[2]:.2f} m"
                f" pos=({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f})"
                f" {self.base_frame} vis={visibility:.2f}",
                throttle_duration_sec=0.5,
            )
            marker = Marker()
            marker.header.frame_id = self.base_frame
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "window_pose"
            marker.id = 0
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = message.position
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.25
            marker.color.g = 1.0
            marker.color.a = 1.0
            marker.lifetime = Duration(seconds=0.5).to_msg()
            self.marker_pub.publish(MarkerArray(markers=[marker]))
            return


def main(args=None):
    rclpy.init(args=args)
    node = WindowDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
