from __future__ import annotations

import math
from typing import Callable, Dict, Optional, Sequence, Tuple

import py_trees
from geometry_msgs.msg import PointStamped, PoseStamped
from py_trees.common import Status
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from imav_bt import blackboard as bb
from imav_bt import clock
from imav_bt import interfaces
from imav_bt.behaviors.base import RosBehaviour
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import Stub
from imav_bt.decorators.policy import AttemptBudget, Deadline

Vec3 = Tuple[float, float, float]
STUB = "stub"
PX4 = "px4"
BACKENDS = (STUB, PX4)
AVAILABLE_BACKENDS = (STUB, PX4)
PX4_BACKEND_NODE = "imav_bt/scripts/px4_flight_manager.py"


def resolve_anchor(name: str, anchors: Dict[str, Sequence[float]]) -> Vec3:
    if name not in anchors:
        known = ", ".join(sorted(anchors)) or "<none defined>"
        raise KeyError(
            f"anchor {name!r} is not defined in config/arena.yaml. Known anchors: {known}"
        )
    raw = anchors[name]
    if len(raw) != 3:
        raise ValueError(f"anchor {name!r} must be [x, y, z], got {raw!r}")
    return (float(raw[0]), float(raw[1]), float(raw[2]))


class SetWaypoint(RosBehaviour):
    """Hand traj_gen the point the next waypoint maneuver flies to.

    `source` reads the drone's own position and the latest hot spot and
    returns the target; the tree supplies one per step. Succeeding a tick
    after the publish keeps the point ahead of the action goal that uses it.
    """

    def __init__(self, name: str, source: Callable, frame_id: str = "odom"):
        super().__init__(name)
        self.source = source
        self.frame_id = frame_id
        self._publisher = None
        self._sent = False
        self._bb = bb.client(f"{name}:waypoint", read=["position", "hotspot"])

    def setup_ros(self, node) -> None:
        self._publisher = node.create_publisher(
            PointStamped, interfaces.TOPIC_TRAJ_GEN_WAYPOINT, 10
        )

    def initialise(self) -> None:
        self._sent = False

    def update(self) -> Status:
        if self._sent:
            return Status.SUCCESS
        target = self.source(self._bb.position, self._bb.hotspot)
        if target is None:
            self.feedback_message = "no target to resolve"
            return Status.FAILURE
        msg = PointStamped()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.point.x, msg.point.y, msg.point.z = (float(value) for value in target)
        self._publisher.publish(msg)
        self._sent = True
        self.info(
            f"waypoint -> ({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f}) "
            f"[{self.frame_id}]"
        )
        self.feedback_message = "waypoint published"
        return Status.RUNNING


class GotoAnchor(RosBehaviour):
    def __init__(
        self,
        name: str,
        position: Optional[Vec3] = None,
        anchor: Optional[str] = None,
        anchors: Optional[Dict[str, Sequence[float]]] = None,
        position_source: Optional[Callable[[], Optional[Vec3]]] = None,
        blackboard_key: Optional[str] = None,
        relative: bool = False,
        z: Optional[float] = None,
        frame_id: str = "odom",
        arrival_tolerance_m: Optional[float] = None,
        z_tolerance_m: Optional[float] = None,
        yaw: Optional[float] = None,
        yaw_source: Optional[Callable[[], Optional[float]]] = None,
        settle_s: float = 0.0,
        offset_m: Vec3 = (0.0, 0.0, 0.0),
        speed_tolerance_mps: Optional[float] = None,
        stable_samples: int = 1,
        time_source: Callable[[], float] = clock.now,
    ):
        super().__init__(name)
        sources = [s for s in (position, anchor, blackboard_key) if s is not None]
        if len(sources) != 1:
            raise ValueError(
                f"{name}: pass exactly one of position=(x, y, z), anchor='name' "
                f"or blackboard_key='name'"
            )
        if relative and position is None:
            raise ValueError(f"{name}: relative needs position=(dx, dy, dz)")
        self.anchor = anchor
        self.blackboard_key = blackboard_key
        self.relative = relative
        self.z = None if z is None else float(z)
        self._anchors = dict(anchors or {})
        self.position = (
            (float(position[0]), float(position[1]), float(position[2]))
            if position is not None
            else None
        )
        self.frame_id = frame_id
        self.arrival_tolerance_m = arrival_tolerance_m
        self.z_tolerance_m = (
            arrival_tolerance_m if z_tolerance_m is None else float(z_tolerance_m)
        )
        self.yaw = yaw
        self.settle_s = float(settle_s)
        self.speed_tolerance_mps = speed_tolerance_mps
        self.stable_samples = int(stable_samples)
        self.offset_m = (
            float(offset_m[0]), float(offset_m[1]), float(offset_m[2])
        )
        self._position_source = position_source
        self._yaw_source = yaw_source
        self._orientation = (0.0, 1.0)
        self._now = time_source
        self.target: Optional[Vec3] = None
        self._published_at = 0.0
        self._inside_since = math.inf
        self._stable_count = 0
        self._publisher = None

        self._bb = bb.client(
            f"{name}:goto",
            read=["goal_status", "goal_status_stamp", "position", "velocity", "odom_valid", "yaw"]
            + ([blackboard_key] if blackboard_key else []),
            write=["active_goal"],
        )

    def setup_ros(self, node) -> None:
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._publisher = node.create_publisher(PoseStamped, interfaces.TOPIC_GOAL, qos)

    def initialise(self) -> None:
        dynamic = self._position_source() if self._position_source is not None else None
        raw = dynamic if dynamic is not None else self._resolve_target()
        if raw is None:
            self.target = None
            return
        self.target = (float(raw[0]), float(raw[1]), float(raw[2]))
        self._inside_since = math.inf
        self._stable_count = 0
        commanded_yaw = (
            self._yaw_source() if self._yaw_source is not None else self.yaw
        )
        self._orientation = (
            (math.sin(commanded_yaw / 2.0), math.cos(commanded_yaw / 2.0))
            if commanded_yaw is not None
            else (0.0, 1.0)
        )

        msg = PoseStamped()
        msg.header.frame_id = self.frame_id
        if self.node is not None:
            msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.target
        msg.pose.orientation.z, msg.pose.orientation.w = self._orientation

        self._published_at = self._now()
        if self._publisher is not None:
            self._publisher.publish(msg)

        self._bb.active_goal = self.target
        label = self.anchor or self.blackboard_key or "position"
        self.info(
            f"goal -> {label} "
            f"({self.target[0]:.2f}, {self.target[1]:.2f}, {self.target[2]:.2f}) "
            f"[{self.frame_id}]"
        )

    def update(self) -> Status:
        if self.target is None:
            self.feedback_message = "no target resolved"
            return Status.FAILURE

        if self.arrival_tolerance_m is not None and self._bb.odom_valid:
            horizontal, vertical = self._offsets()
            speed = math.sqrt(sum(value * value for value in self._bb.velocity))
            stable = (
                horizontal <= self.arrival_tolerance_m
                and vertical <= self.z_tolerance_m
                and (self.speed_tolerance_mps is None or speed <= self.speed_tolerance_mps)
            )
            self._inside_since = min(self._inside_since, self._now()) if stable else math.inf
            self._stable_count = self._stable_count + 1 if stable else 0
            if (self._now() - self._inside_since >= self.settle_s
                    and self._stable_count >= self.stable_samples):
                self.feedback_message = (
                    f"arrived {horizontal:.2f}m horizontally, {vertical:.2f}m vertically"
                )
                return Status.SUCCESS

        status = self._fresh_status()
        if status is None:
            self.feedback_message = "goal sent, awaiting planner"
            return Status.RUNNING

        if interfaces.GoalStatus.is_reached(status):
            if self.arrival_tolerance_m is None:
                self.feedback_message = "planner reports reached"
                return Status.SUCCESS
            return Status.RUNNING

        if interfaces.GoalStatus.is_failure(status):
            self.feedback_message = f"planner rejected the goal: {status}"
            return Status.FAILURE

        if interfaces.GoalStatus.is_accepted(status):
            self.feedback_message = f"planner working ({status})"
            return Status.RUNNING

        self.warn(f"unrecognised goal_status {status!r}; continuing to wait")
        self.feedback_message = f"unrecognised status {status!r}"
        return Status.RUNNING

    def terminate(self, new_status: Status) -> None:
        if new_status != Status.RUNNING:
            self._bb.active_goal = None

    def _fresh_status(self) -> Optional[str]:
        if self._bb.goal_status_stamp < self._published_at:
            return None
        return self._bb.goal_status or None

    def _resolve_target(self) -> Optional[Vec3]:
        if self.blackboard_key is not None:
            base = getattr(self._bb, self.blackboard_key, None)
        elif self.relative:
            x, y, z = self._bb.position
            dx, dy, dz = self.position
            base = (x + dx, y + dy, z + dz)
        elif self.position is not None:
            base = self.position
        else:
            base = resolve_anchor(self.anchor, self._anchors)
        if base is None:
            return None
        dx, dy, dz = self.offset_m
        cos, sin = math.cos(self._bb.yaw), math.sin(self._bb.yaw)
        top = self.z if self.z is not None else float(base[2])
        return (float(base[0]) - dx * cos + dy * sin,
                float(base[1]) - dx * sin - dy * cos,
                top - dz)

    def _offsets(self) -> Tuple[float, float]:
        x, y, z = self._bb.position
        tx, ty, tz = self.target
        return math.hypot(x - tx, y - ty), abs(z - tz)


def goto(
    name: str,
    *,
    deadline: float,
    attempts: int = 1,
    time_source: Callable[[], float] = clock.now,
    **kwargs,
):
    leaf = GotoAnchor(name=name, time_source=time_source, **kwargs)
    node = Deadline(
        name=f"{name} Deadline", child=leaf, duration=deadline, time_source=time_source
    )
    if attempts > 1:
        node = AttemptBudget(name=f"{name} Attempts", child=node, attempts=attempts)
    return node


def flight_backend(config: Optional[dict]) -> str:
    return str((config or {}).get("flight_backend", STUB)).strip().lower()


def validate_flight_backend(name: str) -> str:
    backend = str(name).strip().lower()
    if backend in AVAILABLE_BACKENDS:
        return backend
    known = ", ".join(BACKENDS)
    raise ValueError(
        f"flight_backend: {name!r} is not a backend. Known: {known} "
        f"(available today: {', '.join(AVAILABLE_BACKENDS)})."
    )


def arm_and_takeoff(config: Optional[dict] = None, altitude_m: float = 1.2, ticks: int = 3):
    if flight_backend(config) == PX4:
        return CallService(
            "ArmAndTakeoff",
            service=interfaces.SRV_ARM_TAKEOFF,
            timeout_s=90.0,
        )
    return Stub(
        "ArmAndTakeoff",
        outcome="success",
        ticks=ticks,
        note=f"arm, take off to {altitude_m:.1f}m and hold",
    )


def hover(seconds: float = 2.0, ticks: int = 2) -> Stub:
    return Stub(
        "Hover",
        outcome="success",
        ticks=ticks,
        note=f"hold position for {seconds:.1f}s",
    )


def land(config: Optional[dict] = None, ticks: int = 3):
    if flight_backend(config) == PX4:
        return CallService(
            "Land",
            service=interfaces.SRV_LAND,
            timeout_s=120.0,
        )
    return Stub(
        "Land",
        outcome="success",
        ticks=ticks,
        note="descend and disarm at current position",
    )


def emergency_land(config: Optional[dict] = None, note: str = ""):
    if flight_backend(config) != PX4:
        return None
    return py_trees.decorators.OneShot(
        name="EmergencyLand",
        child=CallService(
            "EmergencyLand: land",
            service=interfaces.SRV_LAND,
            timeout_s=120.0,
        ),
        policy=py_trees.common.OneShotPolicy.ON_SUCCESSFUL_COMPLETION,
    )
