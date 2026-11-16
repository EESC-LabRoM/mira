#!/usr/bin/env python3

import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger


PAYLOAD_SERVICES = {
    "drop_cone": ("release the cone", 0.5),
    "read_continuity": ("read the continuity / buzzer state", 0.2),
}

# Mission 3's single servo: starts at rest and drives to maximum when
# triggered (one-way movement, no automatic return).
SERVO_ACTIONS = {
    "drop_cone": "drop_cone_us",
}


class PayloadNode(Node):
    def __init__(self):
        super().__init__("payload_node")

        self.declare_parameter("backend", "mock")
        self.declare_parameter("fail", "")

        # Physical pin numbering on the J12 connector: GPIO.BOARD.
        self.declare_parameter("servo_pin", 32)
        self.declare_parameter("servo_frequency_hz", 50.0)

        # Trigger pulse: servo's maximum position (adjust to match the mechanism).
        self.declare_parameter("drop_cone_us", 800)

        # Initial safety limits.
        self.declare_parameter("servo_min_us", 500)
        self.declare_parameter("servo_max_us", 2000)

        self.backend = str(self.get_parameter("backend").value)
        self.servo_pin = int(self.get_parameter("servo_pin").value)
        self.servo_frequency_hz = float(
            self.get_parameter("servo_frequency_hz").value
        )
        self.servo_min_us = int(self.get_parameter("servo_min_us").value)
        self.servo_max_us = int(self.get_parameter("servo_max_us").value)

        self.failing = {
            name.strip()
            for name in str(self.get_parameter("fail").value).split(",")
            if name.strip()
        }

        self._gpio = None
        self._pwm = None
        self._servo_lock = threading.Lock()

        if self.backend == "jetson_gpio":
            self._initialize_jetson_gpio()
        elif self.backend != "mock":
            raise ValueError(
                f"Unknown backend: {self.backend!r}. "
                "Use 'mock' or 'jetson_gpio'."
            )

        self._services = [
            self.create_service(
                Trigger,
                f"/payload/{name}",
                self._handler(name, description, duration),
            )
            for name, (description, duration) in PAYLOAD_SERVICES.items()
        ]

        unknown = self.failing - set(PAYLOAD_SERVICES)
        if unknown:
            self.get_logger().warning(
                f"Unknown services in fail: {sorted(unknown)}"
            )

        self.get_logger().info(
            f"payload_node ready | backend={self.backend} | "
            f"{len(self._services)} services"
        )

    def _initialize_jetson_gpio(self):
        try:
            import Jetson.GPIO as GPIO
        except ImportError as exc:
            raise RuntimeError(
                "Jetson.GPIO is not installed or not available."
            ) from exc

        self._gpio = GPIO

        GPIO.setwarnings(True)
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(self.servo_pin, GPIO.OUT, initial=GPIO.LOW)

        # Don't start the PWM here: the servo must stay put (mechanically
        # holding the cone) until the drop_cone service is called. The PWM
        # is only created/started on the first call, in _set_servo_pulse.

        self.get_logger().info(
            f"Servo ready on physical pin {self.servo_pin} (no signal until "
            f"triggered), {self.servo_frequency_hz:.1f} Hz"
        )

    def _pulse_us_to_duty(self, pulse_us):
        if not self.servo_min_us <= pulse_us <= self.servo_max_us:
            raise ValueError(
                f"Pulse {pulse_us} us out of bounds "
                f"{self.servo_min_us}–{self.servo_max_us} us"
            )

        period_us = 1_000_000.0 / self.servo_frequency_hz
        return (pulse_us / period_us) * 100.0

    def _set_servo_pulse(self, pulse_us):
        if self._gpio is None:
            raise RuntimeError("Servo GPIO has not been initialized")

        duty_cycle = self._pulse_us_to_duty(pulse_us)

        with self._servo_lock:
            if self._pwm is None:
                self._pwm = self._gpio.PWM(self.servo_pin, self.servo_frequency_hz)
                self._pwm.start(duty_cycle)
            else:
                self._pwm.ChangeDutyCycle(duty_cycle)

        self.get_logger().info(
            f"Servo: {pulse_us} us, duty cycle {duty_cycle:.3f}%"
        )

    def _handler(self, name, description, duration):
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
                response.message = f"MOCK: {description}"
                self.get_logger().info(f"{name}: {response.message}")
                return response

            if name not in SERVO_ACTIONS:
                response.success = False
                response.message = (
                    f"{name}: service not yet implemented "
                    "on the jetson_gpio backend"
                )
                self.get_logger().warning(response.message)
                return response

            parameter_name = SERVO_ACTIONS[name]
            pulse_us = int(self.get_parameter(parameter_name).value)

            try:
                self._set_servo_pulse(pulse_us)
                time.sleep(duration)

                response.success = True
                response.message = (
                    f"{description}: servo commanded to {pulse_us} us"
                )
                self.get_logger().info(f"{name}: {response.message}")

            except Exception as exc:
                response.success = False
                response.message = f"{name} failed: {exc}"
                self.get_logger().error(response.message)

            return response

        return callback

    def destroy_node(self):
        if self._pwm is not None:
            try:
                self._pwm.stop()
            except Exception:
                pass
            self._pwm = None

        if self._gpio is not None:
            try:
                self._gpio.cleanup(self.servo_pin)
            except Exception:
                pass
            self._gpio = None

        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = PayloadNode()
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
