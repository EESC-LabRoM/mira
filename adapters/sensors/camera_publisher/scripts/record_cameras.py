#!/usr/bin/env python3
"""Record frames from the front (UVC) and down (CSI) cameras to disk.

Front camera comes in as a ROS 2 sensor_msgs/Image topic (published by the
camera_publisher camera_node, see launch/front_camera.launch.py). Down camera
is the CSI raspcam, which is not on a ROS topic and is captured directly via
GStreamer/nvarguscamerasrc, the same way scripts/view_raspcam.py does it.

Usage:
    python3 record_cameras.py
    python3 record_cameras.py --output-dir /home/orin/raptor/images --save-fps 2
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

import gi
gi.require_version("Gst", "1.0")
gi.require_version("GstApp", "1.0")
from gi.repository import Gst, GstApp  # noqa: E402

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

FRONT_DIR_NAME = "front_camera"
DOWN_DIR_NAME = "down_camera"


def build_down_pipeline(sensor_id: int, width: int, height: int, fps: int) -> Gst.Element:
    description = (
        f"nvarguscamerasrc sensor-id={sensor_id} ! "
        f"video/x-raw(memory:NVMM),width={width},height={height},"
        f"framerate={fps}/1,format=NV12 ! "
        "nvvidconv ! video/x-raw,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink name=sink emit-signals=false sync=false max-buffers=1 drop=true"
    )
    return Gst.parse_launch(description)


def pull_down_frame(appsink: GstApp.AppSink, width: int, height: int, timeout_ns: int):
    sample = appsink.try_pull_sample(timeout_ns)
    if sample is None:
        return None
    buf = sample.get_buffer()
    ok, mapinfo = buf.map(Gst.MapFlags.READ)
    if not ok:
        return None
    try:
        frame = np.frombuffer(mapinfo.data, dtype=np.uint8)
        return frame.reshape((height, width, 3)).copy()
    finally:
        buf.unmap(mapinfo)


def image_msg_to_bgr(msg: Image):
    """Decode a sensor_msgs/Image into a BGR numpy array without cv_bridge."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding == "bgr8":
        return data.reshape((msg.height, msg.width, 3))
    if msg.encoding == "rgb8":
        return cv2.cvtColor(data.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
    if msg.encoding == "mono8":
        return cv2.cvtColor(data.reshape((msg.height, msg.width)), cv2.COLOR_GRAY2BGR)
    raise ValueError(f"Unsupported image encoding: {msg.encoding}")


class CameraRecorder(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("camera_recorder")

        self.front_dir = os.path.join(args.output_dir, FRONT_DIR_NAME)
        self.down_dir = os.path.join(args.output_dir, DOWN_DIR_NAME)
        os.makedirs(self.front_dir, exist_ok=True)
        os.makedirs(self.down_dir, exist_ok=True)

        self.save_period = 1.0 / args.save_fps
        self.front_count = 0
        self.down_count = 0
        self._last_front_save = 0.0

        self.create_subscription(
            Image, args.front_topic, self._on_front_image, qos_profile_sensor_data)

        self.down_pipeline = build_down_pipeline(
            args.down_sensor_id, args.down_width, args.down_height, args.down_fps)
        self.down_appsink = self.down_pipeline.get_by_name("sink")
        self.down_pipeline.set_state(Gst.State.PLAYING)
        self.down_width = args.down_width
        self.down_height = args.down_height
        self.down_timeout_ns = 1 * Gst.SECOND

        self.create_timer(self.save_period, self._on_down_timer)

        self.get_logger().info(
            f"Saving front frames to {self.front_dir}, down frames to {self.down_dir} "
            f"at up to {args.save_fps} fps")

    def _on_front_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_front_save < self.save_period:
            return
        self._last_front_save = now
        try:
            frame = image_msg_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=5.0)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        path = os.path.join(self.front_dir, f"{stamp:.6f}.jpg")
        cv2.imwrite(path, frame)
        self.front_count += 1

    def _on_down_timer(self) -> None:
        frame = pull_down_frame(
            self.down_appsink, self.down_width, self.down_height, self.down_timeout_ns)
        if frame is None:
            self.get_logger().warn("down camera: timed out waiting for a frame", throttle_duration_sec=5.0)
            return
        stamp = time.time()
        path = os.path.join(self.down_dir, f"{stamp:.6f}.jpg")
        cv2.imwrite(path, frame)
        self.down_count += 1

    def destroy_node(self) -> bool:
        self.down_pipeline.set_state(Gst.State.NULL)
        self.get_logger().info(
            f"Saved {self.front_count} front frames, {self.down_count} down frames")
        return super().destroy_node()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", default="/home/orin/raptor/images")
    parser.add_argument("--front-topic", default="/front_camera/image_raw")
    parser.add_argument("--save-fps", type=float, default=2.0,
                         help="max frames per second saved for each camera")
    parser.add_argument("--down-sensor-id", type=int, default=0)
    parser.add_argument("--down-width", type=int, default=1280)
    parser.add_argument("--down-height", type=int, default=720)
    parser.add_argument("--down-fps", type=int, default=30,
                         help="capture fps requested from the CSI camera pipeline")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    Gst.init(None)

    rclpy.init()
    node = CameraRecorder(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
