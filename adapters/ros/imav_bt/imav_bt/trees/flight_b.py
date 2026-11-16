from __future__ import annotations

from typing import Optional

import py_trees

from imav_bt import interfaces
from imav_bt.behaviors.bookkeeping import StopRunning
from imav_bt.behaviors.flight import PX4, arm_and_takeoff, flight_backend, land
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import Stub
from imav_bt.decorators.policy import guarded
from imav_bt.trees import mission4_turbine
from imav_bt.trees.flight_a import announce_landing, announce_phase, announce_takeoff

MISSION = "mission4"


def build(config: Optional[dict] = None, arena: Optional[dict] = None):
    config = config or {}
    cfg = (config.get("missions") or {}).get(MISSION) or {}
    mission = (
        guarded(
            name=MISSION,
            child=announce_phase(MISSION, mission4_turbine.build(cfg, arena)),
            deadline=float(cfg.get("deadline_s", 240.0)),
            mission=MISSION,
        )
        if cfg.get("enabled", True)
        else Stub(f"{MISSION} (disabled)", outcome="success")
    )
    live = flight_backend(config) == PX4 and cfg.get("backend") == "live"
    sam = [
        CallService("WaitForDiscDetector", service=interfaces.SRV_DISC_READY, discovery_s=120.0),
        announce_takeoff(arm_and_takeoff(config)),
        mission,
        py_trees.decorators.FailureIsSuccess(
            "Detector Off Or Carry On",
            CallService("StopDiscDetector", service=interfaces.SRV_DISC_STOP),
        ),
    ]
    return py_trees.composites.Sequence(
        "FlightB: M4 Turbine",
        memory=True,
        children=[
            *(sam if live else sam[1:3]),
            announce_landing(land(config)),
            StopRunning(),
        ],
    )
