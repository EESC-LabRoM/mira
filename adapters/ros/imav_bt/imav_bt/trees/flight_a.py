from __future__ import annotations

from typing import Optional

import py_trees

from imav_bt.behaviors.announce import announce
from imav_bt import interfaces
from imav_bt.behaviors.bookkeeping import StopRunning
from imav_bt.behaviors.flight import arm_and_takeoff
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import Stub
from imav_bt.decorators.policy import guarded
from imav_bt.trees import (
    landing,
    mission1_obstacle,
    mission2_darkroom,
    mission3_hotspot,
)

CHAIN = (
    ("mission1", mission1_obstacle),
    ("mission3", mission3_hotspot),
    ("mission2", mission2_darkroom),
)

#: How each mission is announced in the terminal.
PHASES = {
    "mission1": "Phase 1 - obstacle course",
    "mission2": "Phase 2 - dark room",
    "mission3": "Phase 3 - hot spot and cone drop",
    "mission4": "Phase 4 - turbine",
}


def announce_phase(key: str, child):
    """Wrap a mission's own subtree, inside its guard, so the announcement
    reports what the mission did -- not the guard, which turns a failure into
    a skip so the flight can carry on."""
    title = PHASES.get(key, key)
    return announce(
        child,
        f"{title}: starting",
        f"{title}: finished",
        failed=f"{title}: failed",
        stopped=f"{title}: stopped",
        phase=True,
    )


def announce_takeoff(child):
    return announce(child, "Takeoff starting", "Takeoff finished",
                    failed="Takeoff failed")


def announce_landing(child):
    return announce(child, "Landing starting", "Landing finished",
                    failed="Landing failed")


def mission_slot(key: str, module, config: dict, arena: Optional[dict]):
    cfg = (config or {}).get(key) or {}

    if not cfg.get("enabled", True):
        return Stub(
            f"{key} (disabled)",
            outcome="success",
            note=f"enable with missions.{key}.enabled: true in config/missions.yaml",
        )

    return guarded(
        name=key,
        child=announce_phase(key, module.build(cfg, arena)),
        deadline=float(cfg.get("deadline_s", 180.0)),
        attempts=int(cfg.get("attempts", 1)),
        mission=key,
    )


def build(config: Optional[dict] = None, arena: Optional[dict] = None):
    config = config or {}
    missions = config.get("missions") or {}
    mission2 = missions.get("mission2") or {}
    mission3 = missions.get("mission3") or {}
    ready = (
        [
            CallService(
                "WaitForHotspotDetector",
                service=interfaces.SRV_DETECTOR_READY,
                discovery_s=120.0,
            )
        ]
        if mission3.get("enabled", True)
        and mission3.get("maneuver_backend") == "px4"
        else []
    )

    children = [*ready, announce_takeoff(arm_and_takeoff(config))]
    for key, mod in CHAIN:
        children.append(mission_slot(key, mod, missions, arena))
        if key == "mission3" and ready:
            children.append(
                py_trees.decorators.FailureIsSuccess(
                    name="Retire Detector Or Carry On",
                    child=announce(
                        CallService(
                            "ShutdownHotspotDetector",
                            service=interfaces.SRV_SHUTDOWN_DETECTOR,
                            timeout_s=5.0,
                            discovery_s=2.0,
                        ),
                        "Retiring the hot box detector",
                        "Hot box detector shutdown requested",
                        failed="Detector retirement failed - continuing flight",
                    ),
                )
            )
    children.append(
        announce_landing(landing.build(config.get("landing"), arena, config))
    )
    children += (
        [mission2_darkroom.count(mission2)]
        if mission2.get("enabled", True)
        and mission2.get("maneuver_backend") == "traj_gen"
        and not mission2.get("fake")
        else []
    )
    children.append(StopRunning())

    return py_trees.composites.Sequence(
        "FlightA: M1 -> M3 -> M2 -> Precision Land", memory=True, children=children
    )
