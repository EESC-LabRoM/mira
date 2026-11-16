#!/usr/bin/env python3
import os
import shutil
import time

import cv2
import rclpy
from imav_msgs.msg import DollCount
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from baby_counter.model import backend, decode, paint_count, tally

FONT = cv2.FONT_HERSHEY_SIMPLEX
GREEN = (0, 255, 0)
WHITE = (255, 255, 255)

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class BabyCounter(Node):
    def __init__(self):
        super().__init__("baby_counter")

        self.declare_parameter("image_topic", "/down_camera/image")
        self.declare_parameter("count_topic", "/dolls/detection")
        self.declare_parameter("prompt", "doll")
        self.declare_parameter("backend", "transformers")
        self.declare_parameter("model_id", "facebook/sam3")
        self.declare_parameter("device", "cuda")
        self.declare_parameter("dtype", "bfloat16")
        self.declare_parameter("engine", "")
        self.declare_parameter("tokens", "")
        self.declare_parameter("capture_hz", 4.0)
        self.declare_parameter("max_frames", 48)
        self.declare_parameter("max_sweep_s", 60.0)
        self.declare_parameter("score_min", 0.30)
        self.declare_parameter("det_threshold", 0.30)
        self.declare_parameter("new_track_threshold", 0.40)
        self.declare_parameter("iou_min", 0.50)
        self.declare_parameter("min_hits", 2)
        self.declare_parameter("run_dir", "")
        self.declare_parameter("preload", False)

        g = self.get_parameter
        self.prompt = g("prompt").value
        self.backend_name = g("backend").value
        self.capture_period = 1.0 / max(1e-3, g("capture_hz").value)
        self.max_frames = int(g("max_frames").value)
        self.max_sweep_s = g("max_sweep_s").value
        self.score_min = g("score_min").value
        self.iou_min = g("iou_min").value
        self.min_hits = int(g("min_hits").value)
        self.run_dir = g("run_dir").value or os.path.join(
            os.path.expanduser("~"), ".ros", "baby_counter"
        )

        self.frames = []
        self.stamps = []
        self.sweeping = False
        self.sweep_started = 0.0
        self.last_capture = 0.0
        self.counter = None

        self.pub = self.create_publisher(DollCount, g("count_topic").value, 10)
        self.create_subscription(Image, g("image_topic").value, self.on_image, SENSOR_QOS)
        self.create_service(Trigger, "~/start_sweep", self.on_start)
        self.create_service(Trigger, "~/stop_sweep", self.on_stop)
        self.create_service(Trigger, "~/count", self.on_count)
        self.debug_pub = self.create_publisher(Image, "~/debug", 1)
        self.debug = []
        self.debug_index = 0
        self.create_timer(0.5, self.on_debug)

        if g("preload").value:
            self.load()

        self.get_logger().info(
            f"baby_counter: {g('image_topic').value} -> {g('count_topic').value} | "
            f"{self.backend_name} prompt={self.prompt!r} at {g('capture_hz').value:.1f} Hz"
        )

    def load(self):
        if self.counter is not None:
            return
        g = self.get_parameter
        started = time.monotonic()
        self.counter = backend(
            self.backend_name,
            {
                "model_id": g("model_id").value,
                "device": g("device").value,
                "dtype": g("dtype").value,
                "engine": g("engine").value,
                "tokens": g("tokens").value,
                "det_threshold": g("det_threshold").value,
                "new_track_threshold": g("new_track_threshold").value,
            },
        )
        self.get_logger().info(
            f"{self.backend_name} ready in {time.monotonic() - started:.1f}s"
        )

    def on_image(self, msg):
        if not self.sweeping:
            return
        now = time.monotonic()
        if now - self.sweep_started > self.max_sweep_s:
            self.sweeping = False
            self.get_logger().warn(
                f"sweep hit max_sweep_s={self.max_sweep_s:.0f}s; capture stopped at "
                f"{len(self.frames)} frames"
            )
            return
        if now - self.last_capture < self.capture_period or len(self.frames) >= self.max_frames:
            return
        self.last_capture = now
        frame = decode(msg.data, msg.height, msg.width, msg.encoding)
        self.frames.append(frame)
        self.stamps.append(msg.header.stamp)
        cv2.imwrite(
            os.path.join(self.run_dir, f"sweep_{len(self.frames):03d}.jpg"),
            frame[:, :, ::-1],
        )

    def on_debug(self):
        if not self.debug:
            return
        image = self.debug[self.debug_index % len(self.debug)]
        self.debug_index += 1
        self.debug_pub.publish(
            Image(
                height=image.shape[0],
                width=image.shape[1],
                encoding="rgb8",
                step=image.shape[1] * 3,
                data=image.tobytes(),
            )
        )

    def on_start(self, request, response):
        del request
        # A shorter sweep than the last one leaves its frames behind, and they
        # read as part of this one when a count has to be explained.
        shutil.rmtree(self.run_dir, ignore_errors=True)
        os.makedirs(self.run_dir, exist_ok=True)
        self.frames = []
        self.stamps = []
        self.last_capture = 0.0
        self.sweep_started = time.monotonic()
        self.sweeping = True
        response.success = True
        response.message = f"capturing into {self.run_dir}"
        self.get_logger().info(response.message)
        return response

    def on_stop(self, request, response):
        del request
        self.sweeping = False
        response.success = len(self.frames) > 0
        response.message = f"captured {len(self.frames)} frames"
        (self.get_logger().info if response.success else self.get_logger().warn)(
            response.message
        )
        return response

    def on_count(self, request, response):
        del request
        self.sweeping = False
        if not self.frames:
            response.success = False
            response.message = "no frames captured; nothing to count"
            self.get_logger().warn(response.message)
            return response

        self.load()
        started = time.monotonic()
        tracks = self.counter.tracks(
            self.frames, self.prompt, self.score_min, self.iou_min
        )
        count, confidence = tally(tracks, self.min_hits)
        count = min(count, 5)
        elapsed = time.monotonic() - started

        self.debug = []
        for frame, detections in zip(self.frames, self.counter.detections):
            image = frame.copy()
            for (x0, y0, x1, y1), score in detections:
                lo, hi = (int(x0), int(y0)), (int(x1), int(y1))
                cv2.rectangle(image, lo, hi, GREEN, 2)
                cv2.putText(
                    image, f"{score:.2f}", (lo[0], max(14, lo[1] - 4)), FONT, 0.5, GREEN, 1
                )
            cv2.putText(image, f"{count} dolls", (8, 26), FONT, 0.8, WHITE, 2)
            self.debug.append(image)

        msg = DollCount()
        msg.header.stamp = self.stamps[-1]
        msg.count = count
        msg.confidence = float(confidence)
        msg.frames = len(self.frames)
        msg.prompt = self.prompt
        self.pub.publish(msg)

        response.success = True
        response.message = f"{count} dolls (confidence {confidence:.2f})"
        self.get_logger().info(
            f"{paint_count(count)} (confidence {confidence:.2f}) "
            f"from {len(self.frames)} frames in {elapsed:.1f}s"
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BabyCounter()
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
