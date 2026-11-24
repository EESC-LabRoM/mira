from __future__ import annotations

import os
from typing import Optional

import cv2
import py_trees
from ament_index_python.packages import get_package_share_directory

from imav_bt import blackboard as bb
from imav_bt import interfaces
from imav_bt.behaviors.bookkeeping import MarkObjective
from imav_bt.behaviors.flight import goto
from imav_bt.behaviors.perception import AcquireTargetDisc
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import step_factory
from imav_bt.behaviors.timing import Pause
from imav_bt.decorators.policy import SkipOnFailure

MISSION = "mission4"


def tip_m(ahead, calibration_file=None):
    """Ring tip in base_link: `ahead` metres in front of the front camera."""
    calibration = calibration_file or os.path.join(
        get_package_share_directory("mira_description"), "calibration", "calibration_front_mira.yaml"
    )
    storage = cv2.FileStorage(calibration, cv2.FILE_STORAGE_READ)
    transform = storage.getNode("base_link_T_camera_link").mat()
    storage.release()
    x, y, z = transform[:3, 3]
    return (x + float(ahead), y, z)


def _stub_tree(config: dict, arena: dict):
    step = step_factory(config)
    return py_trees.composites.Sequence(
        "Mission 4: Turbine",
        memory=True,
        children=[
            step("PickupHeight", "climb in place to the disk height"),
            step("Pickup", "take the copper disk off the pole"),
            step("Lift", "climb to the contact height"),
            step("Right", "sidestep to the disc bearing"),
            step("AcquireTargetDisc", "latch the disc from SAM3"),
            step("Front1", "touch the disc"),
            step("Back", "step back from the blade"),
            MarkObjective("Mark disc touched", "m4.disc_touched"),
        ],
    )


def _live_tree(config: dict, arena: dict):
    disc = config["disc_m"]
    pickup = config["pickup_disc_m"]
    tx, ty, tz = tip_m(config["tip_m"], config.get("calibration_file"))
    latch = bb.client(f"{MISSION}:disc", read=["disc_latched"])

    def contact(point):
        return (point[0] - tx, point[1] - ty, point[2] - tz)

    def sam():
        return latch.disc_latched and contact(latch.disc_latched)

    def leg(name, **kwargs):
        return goto(name, deadline=30.0, arrival_tolerance_m=0.05, yaw=0.0, **kwargs)

    def shot(k):
        return SkipOnFailure(
            f"Shot {k}",
            py_trees.composites.Sequence(
                f"Touch {k}",
                memory=True,
                children=[
                    leg(f"Front{k}", position=contact(disc),
                        position_source=sam if k % 2 else None, settle_s=0.6),
                    Pause(f"Hold {k}", 2.0),
                ],
            ),
        )

    grab = contact(pickup)

    return py_trees.composites.Sequence(
        "Mission 4: Turbine",
        memory=True,
        children=[
            SkipOnFailure(
                "Pickup or not",
                py_trees.composites.Sequence(
                    "Take disk",
                    memory=True,
                    children=[
                        leg("PickupHeight", position=(0.0, 0.0, 0.0), relative=True, z=grab[2]),
                        leg("Pickup", position=grab, settle_s=1.5, speed_tolerance_mps=0.10),
                        Pause("Grab", 1.0),
                    ],
                ),
            ),
            leg("Lift", position=(grab[0], grab[1], disc[2] - tz)),
            leg("Right", position=(0.0, disc[1] - ty, disc[2] - tz)),
            CallService("StartDiscDetector", service=interfaces.SRV_DISC_START),
            SkipOnFailure("SAM or survey", AcquireTargetDisc("AcquireTargetDisc", timeout_s=15.0)),
            CallService("StopDiscDetector", service=interfaces.SRV_DISC_STOP),
            *[shot(k + 1) for k in range(int(config["shots"]))],
            leg("Back", position=(-float(config["standoff_m"]), 0.0, 0.0), relative=True),
            MarkObjective("Mark disc touched", "m4.disc_touched"),
        ],
    )


def build(config: Optional[dict] = None, arena: Optional[dict] = None):
    tree = _live_tree if (config or {}).get("backend") == "live" else _stub_tree
    return tree(config or {}, arena or {})
