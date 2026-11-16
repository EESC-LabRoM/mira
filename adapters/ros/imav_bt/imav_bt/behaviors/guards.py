from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Optional, Tuple

from imav_bt import blackboard as bb
from imav_bt import clock
from imav_bt.behaviors.base import Condition


@dataclass(frozen=True)
class SafetyLimits:
    min_battery: float = 0.25
    max_odom_age_s: float = 1.0
    geofence: Optional[Tuple[float, float, float, float, float, float]] = None
    require_odom: bool = True


class SafetyTripped(Condition):
    def __init__(
        self,
        name: str = "SafetyTripped",
        limits: Optional[SafetyLimits] = None,
        time_source: Callable[[], float] = clock.now,
    ):
        super().__init__(name)
        self.limits = limits or SafetyLimits()
        self._now = time_source
        self._bb = bb.client(
            f"{name}:safety",
            read=[
                "abort_requested",
                "battery_valid",
                "battery_fraction",
                "odom_valid",
                "odom_stamp",
                "position",
                "running",
            ],
            write=["safety_reason"],
        )

    def _first_problem(self) -> str:
        if self._bb.abort_requested:
            return "operator abort requested"

        if self._bb.battery_valid and self._bb.battery_fraction < self.limits.min_battery:
            return (
                f"battery {self._bb.battery_fraction:.2f} below floor "
                f"{self.limits.min_battery:.2f}"
            )

        if self.limits.require_odom:
            if not self._bb.odom_valid:
                return "no odometry received"
            age = self._now() - self._bb.odom_stamp
            if age > self.limits.max_odom_age_s:
                return (
                    f"odometry stale by {age:.2f}s "
                    f"(limit {self.limits.max_odom_age_s:.2f}s)"
                )

        if self.limits.geofence is not None and self._bb.odom_valid:
            x, y, z = self._bb.position
            xmin, xmax, ymin, ymax, zmin, zmax = self.limits.geofence
            if not (xmin <= x <= xmax and ymin <= y <= ymax and zmin <= z <= zmax):
                return (
                    f"outside geofence at ({x:.2f}, {y:.2f}, {z:.2f}); "
                    f"bounds x[{xmin}, {xmax}] y[{ymin}, {ymax}] z[{zmin}, {zmax}]"
                )

        return ""

    def check(self) -> Tuple[bool, str]:
        if not self._bb.running:
            self._bb.safety_reason = ""
            return False, "idle: safety checks not armed"

        problem = self._first_problem()
        self._bb.safety_reason = problem
        if problem:
            return True, f"EMERGENCY: {problem}"
        return False, "nominal"


class IsRunning(Condition):
    def __init__(self, name: str = "IsRunning"):
        super().__init__(name)
        self._bb = bb.client(f"{name}:running", read=["running"])

    def check(self) -> Tuple[bool, str]:
        running = self._bb.running
        return running, "running" if running else "idle (waiting for set_running)"


class FlightPlanIs(Condition):
    def __init__(self, name: str, plan: str):
        super().__init__(name)
        if plan not in bb.FlightPlan.ALL:
            raise ValueError(f"{name}: unknown flight plan {plan!r}")
        self.plan = plan
        self._bb = bb.client(f"{name}:plan", read=["flight_plan", "running"])

    def check(self) -> Tuple[bool, str]:
        if not self._bb.running:
            return False, "idle"
        selected = self._bb.flight_plan
        if selected == self.plan:
            return True, f"flight plan is {self.plan}"
        return False, f"flight plan is {selected}, not {self.plan}"
