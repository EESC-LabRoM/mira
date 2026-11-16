from __future__ import annotations

from typing import Optional

import py_trees

from imav_bt import interfaces
from imav_bt.behaviors.bookkeeping import MarkObjective
from imav_bt import interfaces
from imav_bt.behaviors.maneuvers import maneuver
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import step_factory

MISSION = "mission2"
DEADLINE_S = 45.0
HOLD_S = 1.0
COUNT_DEADLINE_S = 120.0


def _window_ladder(name: str, direction: str, step):
    return py_trees.composites.Selector(
        name,
        memory=True,
        children=[
            py_trees.composites.Sequence(
                f"{name} via red",
                memory=True,
                children=[
                    step(f"Align{direction}Red", "line up with red window"),
                    step(f"Fly{direction}Red", "fly through red window"),
                    MarkObjective(
                        f"Mark {direction} red", f"m2.{direction.lower()}_red"
                    ),
                ],
            ),
            py_trees.composites.Sequence(
                f"{name} via blue",
                memory=True,
                children=[
                    step(f"Align{direction}Blue", "line up with blue window"),
                    step(f"Fly{direction}Blue", "fly through blue window"),
                    MarkObjective(
                        f"Mark {direction} blue", f"m2.{direction.lower()}_blue"
                    ),
                ],
            ),
        ],
    )


def _optional(name: str, service: str, timeout_s: float = 10.0):
    """A light or a down counter must not eat the mission budget, nor skip the
    exit maneuver behind it in the Sequence."""
    return py_trees.decorators.FailureIsSuccess(
        name=f"{name} Optional",
        child=CallService(name, service, timeout_s=timeout_s),
    )


def count(config: Optional[dict] = None):
    """Resolving the sweep blocks the tree for longer than the flight, so it
    runs once the drone is down."""
    config = config or {}
    return py_trees.composites.Sequence(
        "Count the dolls",
        memory=True,
        children=[
            _optional(
                "CountDolls",
                interfaces.SRV_DOLLS_COUNT,
                float(config.get("count_deadline_s", COUNT_DEADLINE_S)),
            ),
            MarkObjective("Mark counted", "m2.counted"),
        ],
    )


def build(config: Optional[dict] = None, arena: Optional[dict] = None):
    config = config or {}
    if config.get("maneuver_backend") == "traj_gen":
        deadline = float(config.get("maneuver_deadline_s", DEADLINE_S))
        if config.get("fake"):
            return py_trees.composites.Sequence(
                "Mission 2: Face the window",
                memory=True,
                children=[
                    CallService(
                        "StartManeuvers", service=interfaces.SRV_START_MANEUVERS
                    ),
                    CallService(
                        "ReleaseSetpointStream",
                        service=interfaces.SRV_RELEASE_STREAM,
                    ),
                    maneuver("Face the window", "mission2_face", deadline),
                ],
            )
        return py_trees.composites.Sequence(
            "Mission 2: Dark Room",
            memory=True,
            children=[
                CallService(
                    "StartManeuvers", service=interfaces.SRV_START_MANEUVERS
                ),
                CallService(
                    "ReleaseSetpointStream",
                    service=interfaces.SRV_RELEASE_STREAM,
                ),
                maneuver("Enter the dark room", "mission2_enter", deadline),
                _optional("RoomLightOn", interfaces.SRV_PAYLOAD_LEDS_ON),
                _optional("StartSweep", interfaces.SRV_DOLLS_START_SWEEP),
                maneuver("Step right and ahead", "mission2_right", deadline),
                maneuver("Step back to entry", "mission2_left", deadline),
                _optional("StopSweep", interfaces.SRV_DOLLS_STOP_SWEEP),
                maneuver("Exit the dark room", "mission2_exit", deadline),
                _optional("RoomLightOff", interfaces.SRV_PAYLOAD_LEDS_OFF),
                py_trees.timers.Timer("Settle outside the room", duration=HOLD_S),
                MarkObjective("Mark entered", "m2.entered"),
            ],
        )

    step = step_factory(config)
    return py_trees.composites.Sequence(
        "Mission 2: Dark Room",
        memory=True,
        children=[
            step("ApproachRoom", "fly to room face anchor and hold"),
            _window_ladder("Enter room", "Enter", step),
            step("Illuminate", "switch on light"),
            step("SweepAndCount", "sweep room and count dolls"),
            MarkObjective("Mark counted", "m2.counted"),
            _window_ladder("Exit room", "Exit", step),
            step("PublishCount", "display count on screen"),
        ],
    )
