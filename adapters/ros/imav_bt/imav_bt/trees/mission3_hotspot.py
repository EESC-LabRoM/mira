from __future__ import annotations

import os
from typing import Optional

import cv2
import py_trees
from ament_index_python.packages import get_package_share_directory

from imav_bt import interfaces
from imav_bt.behaviors.announce import announce
from imav_bt.behaviors.bookkeeping import MarkObjective
from imav_bt.behaviors.flight import goto, resolve_anchor
from imav_bt.behaviors.perception import latch_boxes, latch_hotspot, wait_for_hotspot
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import step_factory
from imav_bt.behaviors.timing import Pause, with_pauses

MISSION = "mission3"

#: The survey carries the measured centre of the box area.
BOX_ANCHOR = "box_area"


def cone_release_m():
    """Where the cone sits in base_link when the servo lets go."""
    storage = cv2.FileStorage(
        os.path.join(get_package_share_directory("imav_bt"), "Data",
                     "calibration_payload_mira.yaml"),
        cv2.FILE_STORAGE_READ,
    )
    transform = storage.getNode("base_link_T_cone_release").mat()
    storage.release()
    return tuple(transform[:3, 3])


def _stub_tree(config: Optional[dict]):
    step = step_factory(config)

    return py_trees.composites.Sequence(
        "Mission 3: Hot Spot Drop",
        memory=True,
        children=[
            step("ApproachBoxArea", "fly to box area anchor and hold"),
            step("ScanBoxes", "sweep boxes with the down camera"),
            step("SelectHotBox", "pick the hot box"),
            step("HoverOverBox", "hold above selected box"),
            step("BlinkHotspotLed", "blink red LED"),
            MarkObjective("Mark hot box detected", "m3.hotbox_detected"),
            step("DropCone", "release cone"),
            MarkObjective("Mark cone dropped", "m3.cone_dropped"),
        ],
    )


DESCEND = "Descend to drop height"


def _is_step(child) -> bool:
    """Marking an objective is bookkeeping, not a state worth pausing before.
    The descent paces itself: it carries its own wait after the detection."""
    return not isinstance(child, MarkObjective) and child.name not in (DESCEND, "» DropCone")


def _live_tree(config: dict, anchors: dict):
    survey_alt = float(config.get("survey_alt_m", 3.0))
    survey_offset = float(config.get("survey_offset_m", 0.35))
    inspect_alt = float(config.get("inspect_alt_m", 2.0))
    drop_alt = float(config.get("drop_alt_m", 1.5))
    goto_deadline = float(config.get("goto_deadline_s", 45.0))
    tolerance = float(config.get("arrival_tolerance_m", 0.25))
    drop_tolerance = float(config.get("drop_tolerance_m", 0.10))
    drop_speed = float(config.get("drop_speed_tolerance_mps", 0.20))
    drop_samples = int(config.get("drop_stable_samples", 3))
    drop_z_tolerance = float(config.get("drop_z_tolerance_m", 0.08))
    drop_settle = float(config.get("drop_settle_s", 1.5))
    drop_deadline = float(config.get("drop_deadline_s", 15.0))
    pause = float(config.get("state_pause_s", 0.0))
    payload = step_factory(config)
    settle = float(config.get("settle_s", 1.0))
    detect_deadline = float(config.get("detect_deadline_s", 8.0))
    min_confidence = float(config.get("min_confidence", 1.0))
    association_distance = float(config.get("association_distance_m", 0.45))
    boxes = int(config.get("max_boxes", 3))
    survey_samples = int(config.get("survey_samples", 2))
    survey_spread = float(config.get("survey_max_spread_m", 0.35))
    clear_back = float(config.get("clear_back_m", 1.0))
    hot_box_pause = float(config.get("hot_box_pause_s", 1.0))
    blink_s = float(config.get("blink_s", 3.0))
    release = cone_release_m()

    def fly(name, deadline=goto_deadline, arrival_tolerance_m=tolerance, **kwargs):
        return goto(
            name,
            deadline=deadline,
            anchors=anchors,
            arrival_tolerance_m=arrival_tolerance_m,
            **kwargs,
        )

    def survey_point(offset):
        x, y, _ = resolve_anchor(BOX_ANCHOR, anchors)
        return x, y + offset, survey_alt

    def blink():
        confirm = py_trees.decorators.FailureIsSuccess(
            name="Confirm Or Carry On",
            child=announce(
                wait_for_hotspot(
                    "ConfirmHotBox",
                    deadline=blink_s,
                    min_confidence=min_confidence,
                    target_key="hotspot",
                    max_distance=association_distance,
                ),
                "Confirming the hot box while blinking",
                "Hot box confirmed",
                failed="Hot box not reconfirmed - continuing alignment to the latched box",
            ),
        )
        return announce(
            py_trees.composites.Parallel(
                "Blink while hovering",
                policy=py_trees.common.ParallelPolicy.SuccessOnAll(),
                children=[
                    py_trees.decorators.FailureIsSuccess(
                        name="Blink Or Carry On",
                        child=payload("BlinkHotspotLed", "blink the hot spot LED")
                        if config.get("payload_backend") == "stub"
                        else CallService(
                            "BlinkHotspotLed",
                            service=interfaces.SRV_PAYLOAD_BLINK_LED,
                        ),
                    ),
                    confirm,
                    Pause(f"Hover {blink_s:g}s", blink_s),
                ],
            ),
            f"Blinking the hot spot LED for {blink_s:g} s",
            "Hot spot LED blinked",
        )

    def visit(index):
        return py_trees.composites.Sequence(
            f"Inspect box {index}",
            memory=True,
            children=[
                fly(
                    f"VisitBox{index}",
                    blackboard_key=f"box_{index}",
                    z=inspect_alt,
                    settle_s=settle,
                ),
                announce(
                    wait_for_hotspot(
                        f"CheckBox{index}",
                        deadline=detect_deadline,
                        min_confidence=min_confidence,
                        target_key=f"box_{index}",
                        max_distance=association_distance,
                    ),
                    f"Reading box {index}",
                    "Hot box found",
                    failed=f"Box {index} is cold",
                ),
                MarkObjective("Mark hot box detected", "m3.hotbox_detected"),
            ],
        )

    climb = announce(
        fly("ClimbToSurvey", position=(0.0, 0.0, 0.0), relative=True, z=survey_alt),
        f"Climbing to {survey_alt:.1f} m before crossing to the boxes",
        "At survey height",
    )

    survey = py_trees.composites.Sequence(
        "Survey the box circle",
        memory=True,
        children=[
            announce(
                fly(
                    "SurveyBoxes",
                    anchor=BOX_ANCHOR,
                    position_source=lambda: survey_point(-survey_offset),
                    z=survey_alt,
                    settle_s=settle,
                ),
                f"Surveying the south half at {survey_alt:.1f} m",
                "South half surveyed",
            ),
            latch_boxes(
                "LatchBoxes",
                deadline=float(config.get("latch_deadline_s", 10.0)),
                count=boxes,
                samples=survey_samples,
                max_spread=survey_spread,
            ),
            announce(
                fly(
                    "SurveyBoxesNorth",
                    anchor=BOX_ANCHOR,
                    position_source=lambda: survey_point(survey_offset),
                    z=survey_alt,
                    settle_s=settle,
                ),
                f"Surveying the north half at {survey_alt:.1f} m",
                "North half surveyed",
            ),
            latch_boxes(
                "LatchBoxesNorth",
                deadline=float(config.get("latch_deadline_s", 10.0)),
                count=boxes,
                samples=survey_samples,
                max_spread=survey_spread,
                required_count=boxes,
                reset=False,
            ),
        ],
    )

    acquire = py_trees.decorators.FailureIsSuccess(
        name="Hot Box Acquisition",
        child=py_trees.composites.Selector(
            "Find the hot box",
            memory=True,
            children=[visit(index) for index in range(boxes)],
        ),
    )

    centre = fly("CentreOverHotBox", blackboard_key="hotspot", z=inspect_alt,
                 offset_m=release, settle_s=settle,
                 arrival_tolerance_m=drop_tolerance)

    hot_drop = py_trees.composites.Sequence(
        "Hot box drop",
        memory=True,
        children=[
            Pause(f"Pause {hot_box_pause:g}s", hot_box_pause),
            announce(
                centre,
                "Centring over the hot box",
                "Hovering over the hot box",
            ),
            blink(),
            announce(
                fly("HoverOverHotBox", position=(0.0, 0.0, 0.0),
                    position_source=lambda: (*centre.decorated.target[:2], drop_alt - release[2]),
                    deadline=drop_deadline, arrival_tolerance_m=drop_tolerance,
                    z_tolerance_m=drop_z_tolerance, settle_s=drop_settle,
                    speed_tolerance_mps=drop_speed, stable_samples=drop_samples),
                "Descending over the hot box",
                "Over the hot box, ready to drop",
                failed="Hot-box descent failed - trying fallback drop",
            ),
        ],
    )

    descend = py_trees.composites.Selector(
        DESCEND,
        memory=True,
        children=[
            hot_drop,
            announce(
                fly("DescendOverCrate", blackboard_key="box_0", z=drop_alt,
                    offset_m=release, deadline=drop_deadline,
                    arrival_tolerance_m=drop_tolerance,
                    z_tolerance_m=drop_z_tolerance, settle_s=drop_settle,
                    speed_tolerance_mps=drop_speed, stable_samples=drop_samples),
                "Descending over the nearest located box",
                "Over a box, ready to drop",
            ),
            announce(
                fly("DescendInPlace", position=(0.0, 0.0, 0.0), relative=True,
                    z=drop_alt, offset_m=release, deadline=drop_deadline,
                    arrival_tolerance_m=drop_tolerance,
                    z_tolerance_m=drop_z_tolerance, settle_s=drop_settle,
                    speed_tolerance_mps=drop_speed, stable_samples=drop_samples),
                "Descending in place (blind drop)",
                "At drop height, ready to drop",
            ),
        ],
    )

    mission = py_trees.composites.Sequence(
        "Mission 3: Hot Spot Drop",
        memory=True,
        children=with_pauses(
            [
                py_trees.decorators.FailureIsSuccess(
                    name="Stop Or Carry On",
                    child=CallService(
                        "StopManeuvers", service=interfaces.SRV_STOP_MANEUVERS
                    ),
                ),
                py_trees.decorators.FailureIsSuccess(
                    name="Hold Or Carry On",
                    child=CallService(
                        "HoldSetpoint", service=interfaces.SRV_HOLD_STREAM
                    ),
                ),
                py_trees.decorators.FailureIsSuccess(
                    name="Detector Start",
                    child=announce(
                        CallService(
                            "StartDetector", service=interfaces.SRV_START_DETECTOR
                        ),
                        "Starting the hot box detector",
                        "Detector running",
                        failed="Detector unavailable",
                    ),
                ),
                climb,
                py_trees.decorators.FailureIsSuccess(
                    name="Boxes Or Blind Drop",
                    child=survey,
                ),
                acquire,
                descend,
                announce(
                    payload("DropCone", "release the cone")
                    if config.get("payload_backend") == "stub"
                    else CallService(
                        "DropCone", service=interfaces.SRV_PAYLOAD_DROP_CONE
                    ),
                    "Dropping the cone",
                    "Cone released",
                ),
                MarkObjective("Mark cone dropped", "m3.cone_dropped"),
                py_trees.decorators.FailureIsSuccess(
                    name="Detector Off Or Carry On",
                    child=CallService(
                        "StopDetector", service=interfaces.SRV_STOP_DETECTOR
                    ),
                ),
                announce(
                    fly(
                        "ClearOfBoxes",
                        position=(0.0, 0.0, 0.0),
                        relative=True,
                        offset_m=(clear_back, 0.0, 0.0),
                        z=float(config.get("clear_alt_m", survey_alt)),
                    ),
                    "Backing off the boxes and climbing",
                    "Clear of the boxes",
                ),
            ],
            pause,
            _is_step,
        ),
    )

    return py_trees.composites.Parallel(
        "Mission 3: Hot Spot Drop",
        policy=py_trees.common.ParallelPolicy.SuccessOnOne(),
        children=[mission, latch_hotspot("LatchHotSpot", min_confidence)],
    )


def build(config: Optional[dict] = None, arena: Optional[dict] = None):
    config = config or {}
    if config.get("maneuver_backend") == "px4":
        return _live_tree(config, (arena or {}).get("anchors") or {})
    return _stub_tree(config)
