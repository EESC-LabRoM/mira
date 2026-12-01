from __future__ import annotations

from typing import Optional

import py_trees

from imav_bt import blackboard as bb
from imav_bt.behaviors.bookkeeping import StopRunning
from imav_bt.behaviors.flight import emergency_land
from imav_bt.behaviors.guards import FlightPlanIs, SafetyLimits, SafetyTripped
from imav_bt.behaviors.stubs import Stub, step_factory
from imav_bt.trees import flight_a, flight_b


def safety_limits_from(config: Optional[dict]) -> SafetyLimits:
    section = (config or {}).get("safety") or {}
    geofence = section.get("geofence")
    if geofence is not None:
        if len(geofence) != 6:
            raise ValueError(
                "safety.geofence must be [xmin, xmax, ymin, ymax, zmin, zmax], "
                f"got {geofence!r}"
            )
        geofence = tuple(float(v) for v in geofence)

    return SafetyLimits(
        min_battery=float(section.get("min_battery", 0.25)),
        max_odom_age_s=float(section.get("max_odom_age_s", 1.0)),
        geofence=geofence,
        require_odom=bool(section.get("require_odom", True)),
    )


def land_here(config: Optional[dict] = None):
    step = step_factory((config or {}).get("safety"))
    return emergency_land(config) or step(
        "EmergencyLand",
        "controlled descent and disarm at current position",
    )


def safety_branch(config: Optional[dict] = None):
    return py_trees.composites.Sequence(
        "SafetyOverride",
        memory=False,
        children=[
            SafetyTripped("Emergency?", limits=safety_limits_from(config)),
            py_trees.decorators.FailureIsRunning(
                name="Keep responding", child=land_here(config)
            ),
        ],
    )


def run_plan(name, plan, flight_plan, config):
    return py_trees.composites.Sequence(
        f"Run {name}",
        memory=False,
        children=[
            FlightPlanIs(f"Plan is {name}?", flight_plan),
            py_trees.composites.Selector(
                f"{name} or land",
                memory=True,
                children=[
                    plan,
                    py_trees.composites.Sequence(
                        "Land and stop",
                        memory=True,
                        children=[land_here(config), StopRunning()],
                    ),
                ],
            ),
        ],
    )


def flight_plan_runner(
    config: Optional[dict] = None, arena: Optional[dict] = None
):
    return py_trees.composites.Selector(
        "FlightPlanRunner",
        memory=False,
        children=[
            run_plan("FlightA", flight_a.build(config, arena), bb.FlightPlan.FLIGHT_A, config),
            run_plan("FlightB", flight_b.build(config, arena), bb.FlightPlan.FLIGHT_B, config),
        ],
    )


def idle():
    return Stub(
        "Idle",
        outcome="running",
        note="waiting for operator to select flight plan and start",
    )


def build_root(config: Optional[dict] = None, arena: Optional[dict] = None):
    return py_trees.composites.Selector(
        "Root",
        memory=False,
        children=[
            safety_branch(config),
            flight_plan_runner(config, arena),
            idle(),
        ],
    )
