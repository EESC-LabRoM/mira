from __future__ import annotations

from typing import Optional

import py_trees

from imav_bt.behaviors.bookkeeping import MarkObjective
from imav_bt.behaviors.maneuvers import maneuver
from imav_bt.behaviors.stubs import step_factory

CIRCUIT_DEADLINE_S = 90.0
STAGE_DEADLINE_S = 40.0
ENTRY = "win_1"
MISSION = "mission1"

OBJECTIVES = (
    "m1.window_a_blue",
    "m1.bar_red_high",
    "m1.bar_blue_low",
    "m1.tubes",
    "m1.window_b_blue",
)


def build(config: Optional[dict] = None, arena: Optional[dict] = None):
    step = step_factory(config)
    deadline = float((config or {}).get("circuit_deadline_s", CIRCUIT_DEADLINE_S))
    backend = str((config or {}).get("maneuver_backend", "stub"))
    stage_only = bool((config or {}).get("stage_only", False))
    if backend not in ("stub", "traj_gen"):
        raise ValueError(f"unknown Mission 1 maneuver_backend: {backend!r}")

    if backend == "traj_gen":
        fly = [
            maneuver(
                "Stage at the first portal",
                f"stage_{ENTRY}",
                float((config or {}).get("stage_deadline_s", STAGE_DEADLINE_S)),
            ),
            maneuver("Fly the circuit", "circuit", deadline),
        ]
    else:
        fly = [
            step("Stage at the first portal", f"run traj_gen maneuver stage_{ENTRY}"),
            step("Fly the circuit", "run traj_gen maneuver circuit"),
        ]
    if stage_only:
        fly = fly[:1]
    objectives = [] if stage_only else [
        MarkObjective(f"Mark {name}", name) for name in OBJECTIVES
    ]

    return py_trees.composites.Sequence(
        (
            "Mission 1: Center before first portal"
            if stage_only
            else "Mission 1: Obstacle Course"
        ),
        memory=True,
        children=fly + objectives,
    )
