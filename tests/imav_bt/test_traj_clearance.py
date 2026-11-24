#!/usr/bin/env python3
"""Every gate in arena.yaml must clear the arena's collision geometry."""

import os
import unittest

import yaml

from imav_bt.traj_gen.arena import DRONE, clearances, load_world, worst

from paths import IMAV_BT

CONFIG = os.path.join(IMAV_BT, "config", "arena.yaml")


class TestCourseClearance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = load_world()
        cls.gates = yaml.safe_load(open(CONFIG))["gates"]

    def test_the_arena_loads(self):
        self.assertGreater(len(self.world), 50)

    def test_the_box_is_the_real_airframe(self):
        # From imav_arena/config/airframe.yaml, map-aligned for a +y lane.
        self.assertEqual(tuple(round(v, 3) for v in DRONE), (0.320, 0.310, 0.190))

    def test_every_gate_clears(self):
        for g in self.gates:
            mm, who = worst(tuple(g["plane_point"]), self.world)
            self.assertGreater(mm, 0, f"{g['element_id']} hits {who} by {-mm*1000:.0f} mm")


    def test_the_blue_bars_are_checked_at_the_bars_not_between_them(self):
        # The anchor is the midpoint of the pair, where neither bar is near, so
        # a check taken only there reports the bars three times further away
        # than they are at the crossing.
        gate = next(g for g in self.gates if g["element_id"] == "bars_blue")
        x, y, z = gate["plane_point"]
        bar_at_anchor = clearances((x, y, z), self.world)["blue_bar1"]
        bar_at_bar = clearances((x, y - 0.5, z), self.world)["blue_bar1"]
        self.assertGreater(bar_at_anchor, 3 * bar_at_bar)
        self.assertAlmostEqual(bar_at_bar, 0.105, places=3)

    def test_the_blue_bar_altitude_splits_the_gap_evenly(self):
        # Floor below and bar above come out equal, which is what makes 0.20 the
        # right altitude rather than a number someone liked.
        gate = next(g for g in self.gates if g["element_id"] == "bars_blue")
        x, y, z = gate["plane_point"]
        near = clearances((x, y - 0.5, z), self.world)
        self.assertAlmostEqual(near["ground_floor"], near["blue_bar1"], places=3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
