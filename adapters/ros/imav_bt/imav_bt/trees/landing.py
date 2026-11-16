from __future__ import annotations

from typing import Optional

import py_trees

from imav_bt import interfaces
from imav_bt.behaviors.flight import PX4, flight_backend, land
from imav_bt.behaviors.maneuvers import maneuver
from imav_bt.behaviors.perception import wait_for_pad_below
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import step_factory


def build(
    config: Optional[dict] = None,
    arena: Optional[dict] = None,
    root_config: Optional[dict] = None,
):
    config = config or {}
    if not config.get("precision", False):
        return land(root_config)

    if flight_backend(root_config) != PX4:
        step = step_factory(config)
        return py_trees.composites.Sequence(
            "Precision Landing",
            memory=True,
            children=[
                py_trees.decorators.FailureIsSuccess(
                    name="Precision landing unavailable",
                    child=step("PrecisionLanding", "fly the landing approach"),
                ),
                land(root_config),
            ],
        )

    optional = lambda name, service: py_trees.decorators.FailureIsSuccess(
        name=f"{name} Or Carry On",
        child=CallService(name, service=service),
    )
    return py_trees.composites.Sequence(
        "Precision Landing",
        memory=True,
        children=[
            optional("StartManeuvers", interfaces.SRV_START_MANEUVERS),
            optional("ReleaseSetpointStream", interfaces.SRV_RELEASE_STREAM),
            maneuver(
                "Fly landing approach",
                "landing_approach",
                float(config.get("maneuver_deadline_s", 90.0)),
            ),
            optional("StopManeuvers", interfaces.SRV_STOP_MANEUVERS),
            optional("HoldSetpoint", interfaces.SRV_HOLD_STREAM),
            py_trees.decorators.FailureIsSuccess(
                name="Pad not confirmed, land anyway",
                child=wait_for_pad_below(
                    "CheckPadBelow",
                    deadline=float(config.get("pad_deadline_s", 17.0)),
                    dark=int(config.get("pad_dark", 85)),
                    bright=int(config.get("pad_bright", 190)),
                    min_fraction=float(config.get("pad_min_fraction", 0.6)),
                    samples=int(config.get("pad_samples", 3)),
                    topic=str(config.get("pad_topic", "/down_camera/image_raw")),
                ),
            ),
            land(root_config),
        ],
    )
