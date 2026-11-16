#!/usr/bin/env python3
import argparse
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

# adafruit_mlx90640 is vendored as thermal_cam._adafruit_mlx90640 (MIT).
# ament_python_install_package puts the thermal_cam package on sys.path when
# the overlay is sourced, so the import below resolves correctly from install/.
import thermal_cam._adafruit_mlx90640 as adafruit_mlx90640
from thermal_cam.config import default_config_path, load_config
from thermal_cam.sensor import find_bus, read_frame, I2CBus


def _image_msg(array: np.ndarray, encoding: str, stamp, frame_id: str) -> Image:
    msg = Image()
    msg.header.stamp    = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = array.shape[:2]
    msg.encoding  = encoding
    msg.is_bigendian = 0
    msg.step = int(array.strides[0])
    msg.data = array.tobytes()
    return msg


class ThermalCamNode(Node):
    def __init__(self, config: dict, config_path: str):
        super().__init__("thermal_cam")
        self._config = config
        self._frame_id = f"{config['camera_name']}_optical_frame"

        # ── sensor init ──────────────────────────────────────────────────────
        dev = config["i2c_device"] or find_bus(config["i2c_address"])
        self._mlx = adafruit_mlx90640.MLX90640(I2CBus(dev))
        # RefreshRate codes run 0b000 (0.5 Hz) to 0b110 (32 Hz), doubling per step.
        self._mlx.refresh_rate = int(math.log2(config["refresh_rate_hz"])) + 1
        self._buf = [0.0] * 768   # 24 × 32 flat float buffer
        self._skip = 2            # discard first two frames (stale chess subpage)

        self.get_logger().info(
            f"thermal_cam: config={config_path}  dev={dev}  "
            f"rate={config['refresh_rate_hz']} Hz  emissivity={config['emissivity']}  "
            f"threshold={config['hot_threshold_c']} °C"
        )

        # ── publishers ───────────────────────────────────────────────────────
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._pub_raw = self.create_publisher(Image, config["raw_topic"], qos)
        self._pub_viz = self.create_publisher(Image, config["viz_topic"], qos)

        # Timer slightly faster than the sensor register rate so we always
        # drain the new frame without adding a full extra period of latency.
        self.create_timer(1.0 / config["refresh_rate_hz"] * 0.9, self._tick)

    def _tick(self):
        cfg = self._config
        try:
            ta = read_frame(self._mlx, self._buf, cfg["emissivity"],
                            cfg["reflected_temp_offset_c"])
        except (ValueError, RuntimeError, OSError) as exc:
            self.get_logger().warn(f"frame error: {exc}", throttle_duration_sec=2.0)
            return

        if self._skip > 0:
            self._skip -= 1
            return

        stamp = self.get_clock().now().to_msg()

        # raw temperatures in °C, shape (24, 32). The array's pixel order is
        # defined looking at the sensor, so the readout arrives mirrored with
        # respect to the optical frame; fliplr restores a right-handed image.
        frame = np.ascontiguousarray(np.fliplr(
            np.asarray(self._buf, dtype=np.float32).reshape(24, 32)))
        self._pub_raw.publish(_image_msg(frame, "32FC1", stamp, self._frame_id))

        n_hot = int((frame >= cfg["hot_threshold_c"]).sum())
        self.get_logger().info(
            f"max={frame.max():.1f}°C  mean={frame.mean():.1f}°C  "
            f"Ta={ta:.1f}°C  hot_px={n_hot}"
            + ("  ALARM" if n_hot >= cfg["min_hot_px"] else ""),
            throttle_duration_sec=1.0,
        )

        # mono8 on a fixed °C scale; see viz_min_c in thermal_config.yaml
        lo, hi = cfg["viz_min_c"], cfg["viz_max_c"]
        viz = np.clip((frame - lo) * (255.0 / (hi - lo)), 0, 255).astype(np.uint8)
        self._pub_viz.publish(_image_msg(viz, "mono8", stamp, self._frame_id))


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--config-file", default=None,
                        help="thermal_config.yaml; defaults to the installed one")
    parsed, ros_args = parser.parse_known_args(args)
    config_path = parsed.config_file or default_config_path()
    config = load_config(config_path)

    rclpy.init(args=ros_args)
    node = None
    try:
        node = ThermalCamNode(config, config_path)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
