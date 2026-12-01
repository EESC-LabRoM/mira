from __future__ import annotations

import math
import os
from typing import Any, Dict, Optional, Tuple

import py_trees
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from imav_msgs.msg import DollCount
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from imav_bt import blackboard as bb
from imav_bt import clock
from imav_bt import interfaces
from imav_bt.behaviors.bookkeeping import summary
from imav_bt.behaviors.flight import STUB, validate_flight_backend
from imav_bt.trees.root import build_root

CONFIG_FILES = ("bt.yaml", "missions.yaml")


def yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def load_config(
    config_dir: str,
    default_dir: Optional[str] = None,
    arena_file: str = "",
    local_anchors: bool = False,
) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Load mission configuration and the selected arena survey."""
    loaded: Dict[str, Dict[str, Any]] = {}
    for filename in CONFIG_FILES:
        path = os.path.join(config_dir, filename)
        if not os.path.isfile(path) and default_dir:
            path = os.path.join(default_dir, filename)
        if not os.path.isfile(path):
            raise FileNotFoundError(f"{filename} not found in {config_dir}")
        with open(path, "r") as handle:
            loaded[filename] = yaml.safe_load(handle) or {}

    arena_path = arena_file or os.path.join(config_dir, "arena.yaml")
    if not os.path.isfile(arena_path):
        raise FileNotFoundError(f"{arena_path} not found")
    with open(arena_path, "r") as handle:
        arena = yaml.safe_load(handle) or {}

    if local_anchors:
        origin = arena["origin"]
        shift = lambda point: [p - o for p, o in zip(point, origin)]
        arena["anchors"] = {
            name: shift(point) for name, point in arena["anchors"].items()
        }

    bt_cfg = loaded["bt.yaml"]
    missions_cfg = loaded["missions.yaml"]

    config: Dict[str, Any] = {
        "tick_hz": float(bt_cfg.get("tick_hz", 10.0)),
        "snapshot_every_n_ticks": int(bt_cfg.get("snapshot_every_n_ticks", 10)),
        "topics": bt_cfg.get("topics") or {},
        "safety": bt_cfg.get("safety") or {},
        "missions": missions_cfg.get("missions") or {},
        "landing": missions_cfg.get("landing") or {},
        "flight_backend": validate_flight_backend(
            bt_cfg.get("flight_backend", STUB)
        ),
    }
    return config, arena


class BtEngine(Node):
    def __init__(self):
        super().__init__("imav_bt")

        default_dir = self._default_config_dir()
        self.declare_parameter("config_dir", default_dir)
        self.declare_parameter("arena_file", "")
        self.declare_parameter("local_anchors", False)
        self.declare_parameter("flight_plan", bb.FlightPlan.FLIGHT_A)
        self.declare_parameter("mission1_maneuver_backend", "")
        self.declare_parameter("mission3_maneuver_backend", "")
        self.declare_parameter("mission3_payload_backend", "")
        self.declare_parameter("mission3_box_xy", [0.0, 0.0])
        self.declare_parameter("mission4_backend", "")
        self.declare_parameter("mission4_tip_m", 0.0)
        self.declare_parameter("mission4_calibration_file", "")
        self.declare_parameter("flight_backend", "")
        self.declare_parameter("disabled_missions", [""])
        self.declare_parameter("mission1_stage_only", False)
        self.declare_parameter("mission2_fake", False)
        self.declare_parameter("precision_landing", True)
        self.declare_parameter("autostart", False)

        config_dir = self.get_parameter("config_dir").value
        self.config, self.arena = load_config(
            config_dir,
            default_dir,
            str(self.get_parameter("arena_file").value),
            bool(self.get_parameter("local_anchors").value),
        )
        backend = str(self.get_parameter("flight_backend").value)
        if backend:
            self.config["flight_backend"] = validate_flight_backend(backend)
        maneuver_backend = str(
            self.get_parameter("mission1_maneuver_backend").value
        )
        if maneuver_backend:
            self.config["missions"].setdefault("mission1", {})[
                "maneuver_backend"
            ] = maneuver_backend
        mission3_backend = str(
            self.get_parameter("mission3_maneuver_backend").value
        )
        if mission3_backend:
            self.config["missions"].setdefault("mission3", {})[
                "maneuver_backend"
            ] = mission3_backend
        payload_backend = str(
            self.get_parameter("mission3_payload_backend").value
        )
        if payload_backend:
            self.config["missions"].setdefault("mission3", {})[
                "payload_backend"
            ] = payload_backend
        box_xy = list(self.get_parameter("mission3_box_xy").value)
        if any(box_xy):
            self.config["missions"].setdefault("mission3", {})["box_xy"] = box_xy
        mission4_backend = str(self.get_parameter("mission4_backend").value)
        if mission4_backend:
            self.config["missions"].setdefault("mission4", {})[
                "backend"
            ] = mission4_backend
        tip = float(self.get_parameter("mission4_tip_m").value)
        if tip:
            self.config["missions"].setdefault("mission4", {})["tip_m"] = tip
        calibration_file = str(
            self.get_parameter("mission4_calibration_file").value
        )
        if calibration_file:
            self.config["missions"].setdefault("mission4", {})[
                "calibration_file"
            ] = calibration_file
        skipped = [
            name
            for name in self.get_parameter("disabled_missions").value
            if name.strip()
        ]
        if self.get_parameter("mission1_stage_only").value:
            self.config["missions"].setdefault("mission1", {})["stage_only"] = True
            skipped += ["mission2", "mission3"]
        for name in skipped:
            self.config["missions"].setdefault(name, {})["enabled"] = False
        self.get_logger().info(
            f"config loaded from {config_dir}"
            f" | flight_backend={self.config.get('flight_backend', 'stub')}"
            + (f" | disabled: {', '.join(skipped)}" if skipped else "")
        )
        if self.get_parameter("mission2_fake").value:
            self.config["missions"].setdefault("mission2", {})["fake"] = True
        self.config.setdefault("landing", {})["precision"] = bool(
            self.get_parameter("precision_landing").value
        )

        if self.get_parameter("use_sim_time").value:
            clock.bind(
                lambda: self.get_clock().now().nanoseconds * 1e-9
            )
            self.get_logger().info("deadlines follow sim time")

        bb.reset()
        self._bb = bb.client(
            "engine",
            read=["safety_reason"],
            write=[
                "odom_valid",
                "odom_stamp",
                "position",
                "velocity",
                "yaw",
                "goal_status",
                "goal_status_stamp",
                "battery_valid",
                "battery_fraction",
                "running",
                "flight_plan",
                "abort_requested",
                "doll_count",
                "target_disc",
                "target_disc_stamp",
            ],
        )
        self._bb.flight_plan = self._validated_plan(
            self.get_parameter("flight_plan").value
        )

        self.root = build_root(self.config, self.arena)
        self.tree = py_trees.trees.BehaviourTree(self.root)
        py_trees.trees.setup(root=self.root, node=self)

        self._wire_ros()

        self._ticks = 0
        self._snapshot_every = self.config["snapshot_every_n_ticks"]
        tick_hz = self.config["tick_hz"]
        self.create_timer(1.0 / tick_hz, self._on_tick)

        self._autostart = bool(self.get_parameter("autostart").value)
        if self._autostart:
            self.get_logger().warn("autostart is TRUE: arming on first odometry")

        self.get_logger().info(
            f"imav_bt ready | {tick_hz:.1f} Hz | plan={self._bb.flight_plan}"
        )

    @staticmethod
    def _default_config_dir() -> str:
        try:
            from ament_index_python.packages import get_package_share_directory

            return os.path.join(get_package_share_directory("imav_bt"), "config")
        except Exception:
            return os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config"
            )

    def _topic(self, key: str, default: str) -> str:
        return str(self.config["topics"].get(key, default))

    @staticmethod
    def _validated_plan(value: Any) -> str:
        plan = str(value)
        if plan not in bb.FlightPlan.ALL:
            raise ValueError(
                f"flight_plan must be one of {bb.FlightPlan.ALL}, got {plan!r}"
            )
        return plan

    def _wire_ros(self) -> None:
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            Odometry,
            self._topic("odom", interfaces.TOPIC_ODOM),
            self._on_odom,
            sensor_qos,
        )
        self.create_subscription(
            String,
            self._topic("goal_status", interfaces.TOPIC_GOAL_STATUS),
            self._on_goal_status,
            10,
        )
        self.create_subscription(
            BatteryState,
            self._topic("battery", interfaces.TOPIC_BATTERY),
            self._on_battery,
            sensor_qos,
        )
        self.create_subscription(
            DollCount,
            self._topic("dolls", interfaces.TOPIC_DOLLS),
            self._on_dolls,
            10,
        )
        self.create_subscription(
            PoseStamped,
            self._topic("target_disc", interfaces.TOPIC_TARGET_DISC),
            self._on_target_disc,
            sensor_qos,
        )

        self.status_pub = self.create_publisher(String, "~/status", 10)
        self.snapshot_pub = self.create_publisher(String, "~/snapshot", 1)

        self.create_service(SetBool, "~/set_running", self._on_set_running)
        self.create_service(Trigger, "~/abort", self._on_abort)
        self.add_on_set_parameters_callback(self._on_set_parameters)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self._bb.position = (float(p.x), float(p.y), float(p.z))
        self._bb.velocity = (float(v.x), float(v.y), float(v.z))
        self._bb.yaw = float(yaw_from_quaternion(msg.pose.pose.orientation))
        self._bb.odom_valid = True
        self._bb.odom_stamp = clock.now()
        if self._autostart:
            self._autostart = False
            self._bb.running = True
            self.get_logger().info("odometry live: starting the flight plan")

    def _on_goal_status(self, msg: String) -> None:
        self._bb.goal_status = str(msg.data).strip()
        self._bb.goal_status_stamp = clock.now()

    def _on_target_disc(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self._bb.target_disc = (float(p.x), float(p.y), float(p.z))
        self._bb.target_disc_stamp = clock.now()

    def _on_dolls(self, msg: DollCount) -> None:
        self._bb.doll_count = (int(msg.count), float(msg.confidence))

    def _on_battery(self, msg: BatteryState) -> None:
        fraction = float(msg.percentage)
        if fraction > 1.0:
            fraction /= 100.0
        if not math.isfinite(fraction):
            return
        self._bb.battery_fraction = max(0.0, min(1.0, fraction))
        self._bb.battery_valid = True

    def _on_set_running(self, request, response):
        if request.data:
            self._bb.abort_requested = False
            self._bb.running = True
            response.message = f"running: plan={self._bb.flight_plan}"
        else:
            self._bb.running = False
            self._bb.abort_requested = False
            response.message = "stopped and abort latch cleared"
        response.success = True
        self.get_logger().info(response.message)
        return response

    def _on_abort(self, request, response):
        self._bb.abort_requested = True
        response.success = True
        response.message = "abort latched; safety branch takes over next tick"
        self.get_logger().warn(response.message)
        return response

    def _on_set_parameters(self, params):
        for param in params:
            if param.name != "flight_plan":
                continue
            try:
                plan = self._validated_plan(param.value)
            except ValueError as exc:
                return SetParametersResult(successful=False, reason=str(exc))
            if self._bb.running:
                return SetParametersResult(
                    successful=False,
                    reason="refusing to switch flight plan while running",
                )
            self._bb.flight_plan = plan
            self.get_logger().info(f"flight plan set to {plan}")
        return SetParametersResult(successful=True)

    def _on_tick(self) -> None:
        try:
            self.tree.tick()
        except Exception as exc:
            self.get_logger().error(f"tick raised {exc!r}; holding position")
            return

        self._ticks += 1

        message = String()
        reason = self._bb.safety_reason
        message.data = (
            f"tick={self._ticks} root={self.root.status.name} "
            f"{'SAFETY=' + reason + ' ' if reason else ''}| {summary()}"
        )
        self.status_pub.publish(message)

        if self._snapshot_every and self._ticks % self._snapshot_every == 0:
            snapshot = String()
            snapshot.data = py_trees.display.unicode_tree(
                self.root, show_status=True
            )
            self.snapshot_pub.publish(snapshot)


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = BtEngine()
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
