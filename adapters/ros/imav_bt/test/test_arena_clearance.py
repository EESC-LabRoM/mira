#!/usr/bin/env python3
"""Check arena clearance and Mission 1 maneuver wiring."""

import os
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import yaml  # noqa: E402

from imav_bt.behaviors.maneuvers import ExecuteManeuver  # noqa: E402
from imav_bt.trees import mission1_obstacle  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), "../config/arena.yaml")
ARENA = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../sim/imav_arena"))

try:
    from imav_bt.traj_gen.arena import (
        DRONE,
        arena_dir,
        clearances,
        load_world,
        worst,
    )
except Exception:                                            # pragma: no cover
    load_world = None

#: Anchors held to an exact measured value rather than to "clears".
#:
#: The red window opening is 0.400 m wide. It stopped being a geometry problem
#: when the airframe shrank to 0.320: both red anchors now clear by 40 mm. They
#: are still not flown, but the reason changed from "does not fit" to "chosen
#: against", and the two want keeping apart -- see NOT_FLOWN. Asserting the
#: number rather than
#: skipping means the day imav_bt.traj_gen.arena.DRONE shrinks, this test fails and
#: someone deletes the entry -- instead of the exception quietly outliving the
#: reason for it.
#:
#: WIDTH IS ONLY WHAT FAILS FIRST. -1 mm says nothing about the altitude, which
#: is checked by the same number and hidden behind it: the opening spans z 1.00
#: to 1.40, so an anchor off its centre clips a rail as soon as the width stops
#: binding. Both anchors are centred at 1.20 for that reason, and the failure
#: message below says so -- "it fits now" is not the whole verdict.
#: Anchors the tree does not fly, and why. They are excluded from the flown-set
#: assertions but still measured, so the option staying open is a fact on record
#: rather than a memory.
#:
#: The red windows clear by 40 mm since the airframe change. That is the
#: tightest gap on the course by a wide margin -- the blue opening is 140 mm and
#: red_bar_high is 95 -- and red is worth double, so whether to fly it is a
#: scoring-against-risk call that belongs with the error budget, not here.
#: Nothing turns the red rung on today.
NOT_FLOWN = {"window_a_red", "window_b_red"}

#: Anchors whose real margin is not at the anchor. blue_bars_* sit at the
#: midpoint of the pair, where nothing is near -- it reads +325 mm there, and
#: the bars are half the pair spacing either side. Measuring at the anchor is
#: exactly how a 20 mm intersection passed review.
OFF_ANCHOR_Y = {"blue_bars_low", "blue_bars_high"}

#: Half the blue-bar pair spacing: the rows sit this far either side of the
#: anchor, so a survey move carries them instead of going stale.
BAR_ROW_OFFSET_M = 0.5

#: Smallest margin any anchor may fly with, once it is not one of the above.
MIN_CLEARANCE_M = 0.020


def _bar_rows(anchor_y):
    return (anchor_y - BAR_ROW_OFFSET_M, anchor_y + BAR_ROW_OFFSET_M)


def _margin(name, position, world):
    """Worst clearance for one anchor, measured where it actually matters."""
    if name in OFF_ANCHOR_Y:
        x, y, z = position
        return min(min(clearances((x, row, z), world).values())
                   for row in _bar_rows(y))
    return worst(tuple(position), world)[0]


@unittest.skipIf(load_world is None, "imav_arena / imav_bt.traj_gen not importable")
class TestAnchorClearance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = load_world(arena=ARENA)
        with open(CONFIG) as f:
            cls.anchors = yaml.safe_load(f)["anchors"]

    def test_the_arena_loads(self):
        self.assertGreater(len(self.world), 50)

    def test_every_anchor_clears_the_arena(self):
        for name, position in self.anchors.items():
            with self.subTest(anchor=name):
                mm = _margin(name, position, self.world)
                self.assertGreater(
                    mm, MIN_CLEARANCE_M,
                    f"{name} at {position} clears by {mm * 1000:.0f} mm",
                )

    def test_the_blue_bars_are_checked_at_the_bars_not_between_them(self):
        # The trap this whole file exists for. Both anchors sit at the midpoint
        # of the pair, where the bars are half a metre away in y: measured there
        # they look clear by a third of a metre whatever their z. The real
        # margin only exists on the bar rows either side.
        for name, at_bars in (("blue_bars_low", 0.105), ("blue_bars_high", 0.165)):
            x, y, z = self.anchors[name]
            at_anchor = clearances((x, y, z), self.world)["blue_bar1"]
            with self.subTest(anchor=name):
                self.assertAlmostEqual(
                    _margin(name, self.anchors[name], self.world),
                    at_bars, places=3)
                self.assertGreater(at_anchor, at_bars + 0.15,
                                   "the midpoint reading must overstate the "
                                   "margin, or this test proves nothing")

        # And the specific value that got through review: the old anchor sat at
        # z 0.51, which reads +325 mm at the midpoint and -25 mm at the bars.
        midpoint_y = self.anchors["blue_bars_low"][1]
        self.assertGreater(worst((0.0, midpoint_y, 0.51), self.world)[0], 0.27)
        self.assertLess(
            min(min(clearances((0.0, row, 0.51), self.world).values())
                for row in _bar_rows(midpoint_y)),
            0.0)


    def test_the_red_windows_would_fit_but_are_not_flown(self):
        # Recorded, not asserted away: the option exists and costs a config flag.
        for name in NOT_FLOWN:
            self.assertAlmostEqual(
                _margin(name, self.anchors[name], self.world), 0.040, places=3,
                msg=f"{name} margin moved; re-check before flying it")


class TestMissionTree(unittest.TestCase):
    """Read the built tree back: the course is flown as one circuit, after
    staging at its entry."""

    @classmethod
    def setUpClass(cls):
        with open(CONFIG) as f:
            cls.arena = yaml.safe_load(f)["anchors"]
        cls.tree = mission1_obstacle.build(
            {"maneuver_backend": "traj_gen"}, cls.arena
        )

    @staticmethod
    def _maneuvers_under(node):
        return [b.maneuver_id for b in node.iterate()
                if isinstance(b, ExecuteManeuver)]

    def test_the_whole_course_is_one_maneuver(self):
        # Splitting a gate across two goals raced the action round trip and
        # left the drone braking inside a frame. Staging is outside the course.
        maneuvers = self._maneuvers_under(self.tree)
        self.assertEqual(maneuvers, [f"stage_{mission1_obstacle.ENTRY}", "circuit"])
        self.assertEqual(
            [m for m in maneuvers if m.startswith(("approach_", "traverse_", "descend_"))],
            [],
        )

    def test_stage_only_centers_before_win1_without_scoring_the_course(self):
        tree = mission1_obstacle.build(
            {"maneuver_backend": "traj_gen", "stage_only": True}, self.arena
        )
        self.assertEqual(
            self._maneuvers_under(tree),
            [f"stage_{mission1_obstacle.ENTRY}"],
        )
        self.assertFalse(
            any(node.name.startswith("Mark ") for node in tree.iterate())
        )

    def test_every_surveyed_element_is_scored(self):
        with open(CONFIG) as stream:
            elements = yaml.safe_load(stream)["gates"]
        # tube_post is a deviation, not a scored element.
        self.assertEqual(
            len(mission1_obstacle.OBJECTIVES), len(elements) - 1
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
