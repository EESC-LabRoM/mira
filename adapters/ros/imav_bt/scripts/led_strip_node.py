#!/usr/bin/env python3

import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

# One WS2812 strip, two missions: Mission 3 blinks it red over the hot box,
# Mission 2 holds it solid white inside the dark room. Same node/SPI device
# for both since it's the same physical strip and the missions run in the
# same flight, one after another.
SERVICES = {
    "leds_on": ("turn the room light on, white", 0.1, (255, 255, 255)),
    "leds_off": ("turn the room light off", 0.1, (0, 0, 0)),
    "blink_hotspot_led": ("blink the hot-spot LED", 1.0, None),
}


def _ws2812_encode_byte(value):
    packed = 0
    for i in range(7, -1, -1):
        bit = (value >> i) & 1
        packed = (packed << 3) | (0b110 if bit else 0b100)
    return [(packed >> 16) & 0xFF, (packed >> 8) & 0xFF, packed & 0xFF]


def _ws2812_frame(led_count, r, g, b):
    pixel = _ws2812_encode_byte(g) + _ws2812_encode_byte(r) + _ws2812_encode_byte(b)
    frame = pixel * led_count
    frame += [0] * 140  # reset pulse (>50us low)
    return frame


class LedStripNode(Node):
    def __init__(self):
        super().__init__("led_strip_node")
        self.declare_parameter("backend", "mock")
        self.declare_parameter("fail", "")
        self.declare_parameter("led_spi_bus", 0)
        self.declare_parameter("led_spi_device", 0)
        self.declare_parameter("led_spi_hz", 2400000)
        self.declare_parameter("led_count", 5)
        self.declare_parameter("led_r", 255)
        self.declare_parameter("led_g", 0)
        self.declare_parameter("led_b", 0)
        self.declare_parameter("led_blink_count", 3)
        self.declare_parameter("led_blink_interval_s", 0.3)

        self.backend = str(self.get_parameter("backend").value)
        self.failing = {
            name.strip()
            for name in str(self.get_parameter("fail").value).split(",")
            if name.strip()
        }
        self._spi = None
        self._lock = threading.Lock()

        if self.backend == "jetson_gpio":
            self._initialize_spi()
        elif self.backend != "mock":
            raise ValueError(
                f"Unknown backend: {self.backend!r}. "
                "Use 'mock' or 'jetson_gpio'."
            )

        self._services = [
            self.create_service(
                Trigger, f"/payload/{name}", self._handler(name, text, duration, rgb)
            )
            for name, (text, duration, rgb) in SERVICES.items()
        ]

        unknown = self.failing - set(SERVICES)
        if unknown:
            self.get_logger().warning(
                f"Unknown services in fail: {sorted(unknown)}"
            )

        self.get_logger().info(f"led_strip_node ready | backend={self.backend}")

    def _initialize_spi(self):
        import spidev

        bus = int(self.get_parameter("led_spi_bus").value)
        device = int(self.get_parameter("led_spi_device").value)
        self._spi = spidev.SpiDev()
        self._spi.open(bus, device)
        self._spi.max_speed_hz = int(self.get_parameter("led_spi_hz").value)
        self._spi.mode = 0
        self.get_logger().info(f"LED strip via SPI{bus}.{device} (DATA on MOSI)")

    def _set_leds(self, r, g, b):
        if self._spi is None:
            raise RuntimeError("LED SPI has not been initialized")

        led_count = int(self.get_parameter("led_count").value)
        frame = _ws2812_frame(led_count, r, g, b)

        with self._lock:
            self._spi.xfer2(frame)

    def _blink_hotspot_led(self):
        r = int(self.get_parameter("led_r").value)
        g = int(self.get_parameter("led_g").value)
        b = int(self.get_parameter("led_b").value)
        blinks = int(self.get_parameter("led_blink_count").value)
        interval = float(self.get_parameter("led_blink_interval_s").value)

        for _ in range(blinks):
            self._set_leds(r, g, b)
            time.sleep(interval)
            self._set_leds(0, 0, 0)
            time.sleep(interval)

    def _handler(self, name, text, duration, rgb):
        def callback(request, response):
            del request

            if name in self.failing:
                response.success = False
                response.message = f"MOCK: {name} forced to fail"
                self.get_logger().warning(response.message)
                return response

            if self.backend == "mock":
                time.sleep(duration)
                response.success = True
                response.message = f"MOCK: {text}"
                self.get_logger().info(f"{name}: {response.message}")
                return response

            try:
                if rgb is None:
                    self._blink_hotspot_led()
                else:
                    self._set_leds(*rgb)
                response.success = True
                response.message = text
                self.get_logger().info(f"{name}: {response.message}")
            except Exception as exc:
                response.success = False
                response.message = f"{name} failed: {exc}"
                self.get_logger().error(response.message)

            return response

        return callback

    def destroy_node(self):
        if self._spi is not None:
            try:
                self._spi.close()
            except Exception:
                pass
            self._spi = None

        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = LedStripNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
