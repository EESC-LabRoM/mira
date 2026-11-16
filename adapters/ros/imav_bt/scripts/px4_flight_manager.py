#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from imav_bt import interfaces

NAN = float("nan")
GROUND_ALT = 0.3

IDLE = "idle"
CLIMBING = "climbing"
CRUISING = "cruising"
HOLDING = "holding"
LANDING = "landing"


def to_ned(x, y, z, local_flu=False):
    return (x, -y, -z) if local_flu else (y, x, -z)

def yaw_to_ned(yaw, local_flu=False):
    return -yaw if local_flu else math.pi / 2.0 - yaw

def angle_error(target, current):
    return math.atan2(math.sin(target - current), math.cos(target - current))


def pose_yaw(orientation):
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
    )


class PX4FlightManager(Node):
    def __init__(self):
        super().__init__("px4_flight_manager")

        self.declare_parameter("takeoff_alt", 2.0)
        self.declare_parameter("min_local_alt", 1.5)
        self.declare_parameter("climb_rate", 0.5)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("stream_samples", 10)
        self.declare_parameter("arrive_tolerance", 0.1)
        self.declare_parameter("settle_speed", 0.07)
        self.declare_parameter("timeout_s", 60.0)
        self.declare_parameter("hold_setpoint", True)
        self.declare_parameter("cruise_speed", 0.5)
        self.declare_parameter("local_flu", False)
        self.declare_parameter("goal_topic", interfaces.TOPIC_GOAL)
        self.declare_parameter("goal_yaw", False)
        self.declare_parameter("arrive_yaw_tolerance", 0.10)
        self.declare_parameter("goal_status_topic", interfaces.TOPIC_GOAL_STATUS)

        self.takeoff_alt = float(self.get_parameter("takeoff_alt").value)
        self.min_local_alt = float(self.get_parameter("min_local_alt").value)
        self.climb_rate = float(self.get_parameter("climb_rate").value)
        self.stream_samples = int(self.get_parameter("stream_samples").value)
        self.arrive_tolerance = float(
            self.get_parameter("arrive_tolerance").value
        )
        self.settle_speed = float(self.get_parameter("settle_speed").value)
        self.timeout_s = float(self.get_parameter("timeout_s").value)
        self.hold_setpoint = bool(self.get_parameter("hold_setpoint").value)
        self.cruise_speed = float(self.get_parameter("cruise_speed").value)
        self.local_flu = bool(self.get_parameter("local_flu").value)
        self.goal_yaw = bool(self.get_parameter("goal_yaw").value)
        self.arrive_yaw_tolerance = float(
            self.get_parameter("arrive_yaw_tolerance").value
        )
        rate_hz = float(self.get_parameter("rate_hz").value)

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos
        )
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", px4_qos
        )
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status", self.on_status, px4_qos
        )
        self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position",
            self.on_position,
            px4_qos,
        )
        self.status_pub = self.create_publisher(
            String, self.get_parameter("goal_status_topic").value, 10
        )
        self.create_subscription(
            PoseStamped, self.get_parameter("goal_topic").value, self.on_goal, 10
        )

        self.status = None
        self.position = None
        self.peak_alt = float("-inf")
        self.state = IDLE
        self.ticks = 0
        self.climb_ticks = 0
        self.target = None
        self.goal = None
        self.target_yaw = 0.0
        self.floor_down = 0.0

        group = ReentrantCallbackGroup()
        self.create_timer(1.0 / rate_hz, self.tick, callback_group=group)
        self.create_service(
            Trigger,
            "~/arm_takeoff",
            self.on_arm_takeoff,
            callback_group=group,
        )
        self.create_service(
            Trigger, "~/land", self.on_land, callback_group=group
        )
        self.create_service(
            Trigger, "~/hold_stream", self.on_hold_stream, callback_group=group
        )
        self.create_service(
            Trigger, "~/release_stream", self.on_release_stream, callback_group=group
        )

        self.get_logger().info(
            f"px4_flight_manager: OFFBOARD stream at {rate_hz:.0f} Hz, "
            f"takeoff to {self.takeoff_alt:.2f} m, "
            f"goals at {self.cruise_speed:.2f} m/s"
        )

    def on_status(self, msg):
        was_offboard = self.offboard
        self.status = msg
        if was_offboard and not self.offboard:
            self.state = IDLE
            self.target = self.goal = None
            self.get_logger().warn("PX4 left OFFBOARD; stopped setpoint stream")

    def on_position(self, msg):
        self.position = msg
        if self.state == CLIMBING:
            self.peak_alt = max(self.peak_alt, -float(msg.z))

    @property
    def armed(self):
        return (
            self.status is not None
            and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )

    @property
    def offboard(self):
        return (
            self.status is not None
            and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

    @property
    def airborne(self):
        return (
            self.position is not None and -float(self.position.z) > GROUND_ALT
        )

    @property
    def holding(self):
        if self.position is None or self.goal is None:
            return False
        error = math.sqrt(
            sum((value - target) ** 2 for value, target in zip(
                (self.position.x, self.position.y, self.position.z), self.goal
            ))
        )
        speed = math.sqrt(
            self.position.vx ** 2 + self.position.vy ** 2 + self.position.vz ** 2
        )
        return (
            self.peak_alt >= self.min_local_alt
            and error <= self.arrive_tolerance
            and speed <= self.settle_speed
            and (
                not self.goal_yaw
                or abs(angle_error(self.target_yaw, self.position.heading))
                <= self.arrive_yaw_tolerance
            )
        )

    def on_goal(self, msg):
        """A goal from the tree: the setpoint walks there, it does not jump.

        The walk starts from the vehicle, not from whatever this node last
        commanded: between takeoff and the first goal another producer may own
        the stream -- traj_gen flies the Mission 1 circuit -- and a stale
        target would dash the drone back to it before setting off.
        """
        if self.state not in (CRUISING, HOLDING):
            self.publish_status(f"{interfaces.GoalStatus.REJECTED_PREFIX}not airborne")
            return
        p = msg.pose.position
        self.goal = to_ned(float(p.x), float(p.y), float(p.z), self.local_flu)
        self.target = (
            float(self.position.x),
            float(self.position.y),
            float(self.position.z),
        )
        if self.goal_yaw:
            self.target_yaw = yaw_to_ned(pose_yaw(msg.pose.orientation), self.local_flu)
        elif not math.isnan(self.position.heading):
            self.target_yaw = float(self.position.heading)
        self.state = CRUISING
        self.publish_status(interfaces.GoalStatus.ACCEPTED)
        self.get_logger().info(
            f"goal -> NED ({self.goal[0]:.2f}, {self.goal[1]:.2f}, {self.goal[2]:.2f})"
        )

    def on_hold_stream(self, request, response):
        del request
        response.success = self.state in (CRUISING, HOLDING)
        response.message = (
            "holding the setpoint stream" if response.success else "not airborne"
        )
        if response.success:
            self.hold_setpoint = True
            self.target = self.goal = (
                float(self.position.x),
                float(self.position.y),
                float(self.position.z),
            )
            self.target_yaw = (
                float(self.position.heading)
                if not math.isnan(self.position.heading)
                else self.target_yaw
            )
        return response

    def on_release_stream(self, request, response):
        del request
        response.success = self.state in (CRUISING, HOLDING)
        response.message = (
            "released the setpoint stream" if response.success else "not airborne"
        )
        if response.success:
            self.hold_setpoint = False
            self.target = self.goal = None
            self.state = HOLDING
        return response

    def publish_status(self, status):
        message = String()
        message.data = status
        self.status_pub.publish(message)

    def step_toward(self, goal):
        """One tick of travel from the current setpoint toward the goal."""
        step = self.cruise_speed / max(1.0, self._rate())
        delta = [g - t for g, t in zip(goal, self.target)]
        distance = math.sqrt(sum(d * d for d in delta))
        if distance <= step:
            return tuple(goal)
        return tuple(t + d * step / distance for t, d in zip(self.target, delta))

    def tick(self):
        if self.state == IDLE:
            return
        self.ticks += 1
        if self.state == CLIMBING and self.armed:
            self.climb_ticks += 1
        now = int(self.get_clock().now().nanoseconds / 1000)

        mode = OffboardControlMode()
        mode.timestamp = now
        mode.position = True
        self.mode_pub.publish(mode)

        if self.state == CRUISING:
            self.target = self.step_toward(self.goal)
            if self.target == self.goal and self.holding:
                self.state = HOLDING
                self.publish_status(interfaces.GoalStatus.REACHED)

        if self.target is None or (self.state == HOLDING and not self.hold_setpoint):
            return
        north, east, down = self.target
        if self.state == CLIMBING:
            travelled = (
                self.climb_rate * self.climb_ticks / max(1.0, self._rate())
            )
            down = max(down, self.floor_down - travelled)

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = now
        setpoint.position = [float(north), float(east), float(down)]
        setpoint.velocity = [NAN, NAN, NAN]
        setpoint.acceleration = [NAN, NAN, NAN]
        setpoint.yaw = float(self.target_yaw)
        self.setpoint_pub.publish(setpoint)

    def _rate(self):
        return float(self.get_parameter("rate_hz").value)

    def send_command(self, command, **params):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = command
        for name, value in params.items():
            setattr(msg, name, float(value))
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def on_arm_takeoff(self, request, response):
        del request
        if self.state == HOLDING:
            response.success = True
            response.message = "already airborne and holding"
            return response
        if self.state in (CLIMBING, LANDING):
            response.success = False
            response.message = f"flight transition already in progress: {self.state}"
            return response
        if self.position is None or self.status is None:
            response.success = False
            response.message = "no PX4 telemetry"
            return response

        start = self.position
        self.floor_down = float(start.z)
        target_down = min(
            self.floor_down - self.takeoff_alt, -self.min_local_alt
        )
        self.target = self.goal = (float(start.x), float(start.y), target_down)
        self.target_yaw = (
            float(start.heading) if not math.isnan(start.heading) else 0.0
        )
        self.ticks = 0
        self.climb_ticks = 0
        self.peak_alt = float("-inf")
        self.state = CLIMBING

        deadline = self._deadline()
        if not self._wait(lambda: self.ticks >= self.stream_samples, deadline):
            return self._fail(response, "setpoint stream never started")

        self.send_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0
        )
        if not self._wait(lambda: self.offboard, deadline):
            return self._fail(response, "PX4 did not enter OFFBOARD")

        self.send_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0
        )
        if not self._wait(lambda: self.armed, deadline):
            return self._fail(response, "PX4 did not arm")

        if not self._wait(lambda: self.holding, deadline):
            return self._fail(
                response,
                f"did not settle above {self.min_local_alt:.2f} m local "
                f"(peaked at {self.peak_alt:.2f} m)",
            )

        self.state = HOLDING
        response.success = True
        response.message = (
            f"airborne, peaked at {self.peak_alt:.2f} m local, now "
            f"{-self.position.z:.2f} m, armed and holding OFFBOARD"
        )
        return response

    def on_land(self, request, response):
        del request
        if self.state == IDLE:
            response.success = True
            response.message = "not airborne"
            return response

        self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.state = LANDING
        self.target = self.goal = None

        if not self._wait(lambda: not self.armed, self._deadline()):
            response.success = False
            response.message = "commanded LAND but vehicle is still armed"
            return response

        self.state = IDLE
        response.success = True
        response.message = "landed and disarmed"
        return response

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _deadline(self):
        return self._now() + self.timeout_s

    def _wait(self, predicate, deadline, poll_s=0.02):
        while rclpy.ok() and self._now() < deadline:
            if predicate():
                return True
            time.sleep(poll_s)
        return False

    def _fail(self, response, message):
        self.state = IDLE
        self.goal = None
        self.get_logger().error(message)
        self.target = None
        if self.armed and self.airborne:
            self.get_logger().error("aborting: commanding LAND while still armed")
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.state = LANDING
            self._wait(lambda: not self.airborne, self._deadline())
        if self.armed and not self.airborne:
            self.send_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0
            )
            self._wait(lambda: not self.armed, self._deadline())
        self.state = LANDING if self.armed else IDLE
        response.success = False
        response.message = message
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PX4FlightManager()
        executor = rclpy.executors.MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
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
