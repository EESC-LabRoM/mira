#!/usr/bin/env python3
"""Segment geometry, joined-path continuity and the replan lock."""

import math
import unittest

from imav_bt.traj_gen.path import CircuitPath, Gate
from imav_bt.traj_gen.segments import GateSegment, LinkSegment, _quintic, _poly, _dpoly, _ddpoly


def speed(v):
    return math.sqrt(sum(c * c for c in v))


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


# The obstacle lane, using the plan's altitudes. Placeholder x/y, real z.
# The lane as it stands in imav_arena/arena.sdf: along +y, obstacles 1.0 m
# apart, altitudes checked against the world's collision geometry.
COURSE = [
    Gate("win_1", (-0.35, -5.50, 1.20), (0, 1, 0), 1.0, half_length=0.3),
    Gate("bar_red", (0.0, -4.50, 2.20), (0, 1, 0), 1.0, half_length=0.3),
    Gate("bars_blue", (0.0, -3.00, 0.20), (0, 1, 0), 1.0, half_length=0.8),
    Gate("tubes", (-0.14, -0.80, 0.71), (0, 1, 0), 1.0, half_length=0.3),
    Gate("tube_post", (-0.40, 0.21, 1.00), (0, 1, 0), 1.0, half_length=0.15),
    Gate("win_2", (-0.35, 1.20, 1.20), (0, 1, 0), 1.0, half_length=0.3),
]


class TestGateSegment(unittest.TestCase):
    def test_spans_half_a_metre_either_side_of_the_plane(self):
        g = GateSegment((0.0, -4.5, 2.2), (0, 1, 0), v_gate=1.0)
        self.assertAlmostEqual(g.start[1], -5.0)
        self.assertAlmostEqual(g.end[1], -4.0)

    def test_velocity_is_constant_across_the_plane(self):
        g = GateSegment((0.0, -4.5, 2.2), (0, 1, 0), v_gate=1.3)
        speeds = [speed(g.evaluate(g.duration * k / 20)[1]) for k in range(21)]
        for s in speeds:
            self.assertAlmostEqual(s, 1.3, places=9)

    def test_zero_acceleration_is_what_keeps_pitch_out_of_the_gate(self):
        # 15 deg of pitch adds 402*sin(15) = 104 mm of vertical footprint,
        # which is the entire margin under the low blue bars.
        g = GateSegment((0.0, -3.0, 0.2), (0, 1, 0), v_gate=1.0)
        dt = 1e-4
        for k in range(20):
            t = g.duration * k / 20
            v0, v1 = g.evaluate(t)[1], g.evaluate(t + dt)[1]
            self.assertAlmostEqual(speed(tuple((b - a) / dt for a, b in zip(v0, v1))), 0.0, places=6)

    def test_blue_bars_are_one_segment_covering_both(self):
        g = GateSegment((0.0, -3.0, 0.2), (0, 1, 0), v_gate=1.0, half_length=0.8)
        self.assertAlmostEqual(dist(g.start, g.end), 1.6)


class TestQuintic(unittest.TestCase):
    def test_matches_the_minimum_jerk_polynomial(self):
        c = _quintic(0.0, 0.0, 1.0, 0.0, 1.0)
        self.assertAlmostEqual(c[3], 10.0)
        self.assertAlmostEqual(c[4], -15.0)
        self.assertAlmostEqual(c[5], 6.0)

    def test_satisfies_all_six_boundary_conditions(self):
        p0, v0, p1, v1, T = 1.0, 0.4, -2.0, -0.9, 1.7
        c = _quintic(p0, v0, p1, v1, T)
        self.assertAlmostEqual(_poly(c, 0.0), p0)
        self.assertAlmostEqual(_dpoly(c, 0.0), v0)
        self.assertAlmostEqual(_ddpoly(c, 0.0), 0.0)
        self.assertAlmostEqual(_poly(c, T), p1)
        self.assertAlmostEqual(_dpoly(c, T), v1)
        self.assertAlmostEqual(_ddpoly(c, T), 0.0, places=9)


class TestLinkSegment(unittest.TestCase):
    def test_respects_both_limits(self):
        link = LinkSegment((0, 0, 0), (1, 0, 0), (1, 0, 1), (1, 0, 0), v_max=2.5, a_max=3.0)
        v_peak, a_peak = link.peak()
        self.assertLessEqual(v_peak, 2.5 + 1e-6)
        self.assertLessEqual(a_peak, 3.0 + 1e-6)

    def test_acceleration_limit_binds_on_short_lane_links(self):
        # A lane link is well under a metre, so it is the acceleration limit
        # that sets the duration -- the drone never reaches transit speed here.
        link = LinkSegment((0, -5.2, 1.26), (0, 1, 0), (0, -4.8, 2.20), (0, 1, 0),
                           v_max=2.5, a_max=3.0)
        v_peak, a_peak = link.peak()
        self.assertLess(v_peak, 2.5)
        self.assertAlmostEqual(a_peak, 3.0, delta=0.35)

    def test_speed_limit_binds_on_a_long_leg(self):
        link = LinkSegment((0, 0, 1.2), (0, 1, 0), (0, 20.0, 1.2), (0, 1, 0),
                           v_max=2.5, a_max=3.0)
        v_peak, a_peak = link.peak()
        self.assertAlmostEqual(v_peak, 2.5, delta=0.3)
        self.assertLess(a_peak, 3.0)


class TestCircuitPath(unittest.TestCase):
    def setUp(self):
        self.path = CircuitPath(COURSE)

    def test_alternates_gate_and_link(self):
        kinds = [type(s).__name__ for s in self.path.segments]
        self.assertEqual(kinds, ["GateSegment", "LinkSegment"] * 5 + ["GateSegment"])
    def test_link_targets_the_gate_at_its_end(self):
        for gate in COURSE:
            segment = self.path.gate_index[gate.element_id]
            self.assertEqual(
                self.path.element_at(self.path.starts[max(0, segment - 1)]),
                gate.element_id,
            )


    def test_position_is_continuous_across_every_seam(self):
        for t in self.path.starts[1:]:
            before = self.path.evaluate(t - 1e-6)[0]
            after = self.path.evaluate(t + 1e-6)[0]
            self.assertLess(dist(before, after), 1e-3)

    def test_velocity_is_continuous_across_every_seam(self):
        # The "done when" condition of the issue.
        for t in self.path.starts[1:]:
            before = self.path.evaluate(t - 1e-6)[1]
            after = self.path.evaluate(t + 1e-6)[1]
            self.assertLess(dist(before, after), 1e-3)

    def test_every_gate_is_crossed_at_constant_speed(self):
        for gate in COURSE:
            i = self.path.gate_index[gate.element_id]
            seg = self.path.segments[i]
            t0 = self.path.starts[i]
            speeds = [speed(self.path.evaluate(t0 + seg.duration * k / 20)[1]) for k in range(21)]
            self.assertAlmostEqual(max(speeds) - min(speeds), 0.0, places=6)


class TestReplanLock(unittest.TestCase):
    def setUp(self):
        self.path = CircuitPath(COURSE)

    def test_accepted_before_the_gate_segment(self):
        self.assertTrue(self.path.replan("tubes", (0.05, 0.0, 0.0), t=0.0))

    def test_rejected_once_inside_the_gate_segment(self):
        i = self.path.gate_index["tubes"]
        inside = self.path.starts[i] + 0.1
        self.assertFalse(self.path.replan("tubes", (0.05, 0.0, 0.0), t=inside))

    def test_a_rejected_replan_leaves_the_path_untouched(self):
        i = self.path.gate_index["tubes"]
        inside = self.path.starts[i] + 0.1
        before = self.path.evaluate(inside)[0]
        self.path.replan("tubes", (0.30, 0.0, 0.0), t=inside)
        self.assertEqual(self.path.evaluate(inside)[0], before)

    def test_replans_do_not_leak_between_paths_built_from_the_same_survey(self):
        other = CircuitPath(COURSE)
        self.path.replan("tubes", (0.30, 0.0, 0.0), t=0.0)
        i = other.gate_index["tubes"]
        self.assertAlmostEqual(other.segments[i].start[0],
                               next(g for g in COURSE if g.element_id == "tubes").plane_point[0])

    def test_offset_replaces_rather_than_accumulates(self):
        # The corrector publishes an absolute filtered offset, so applying two
        # in a row must land on the second, not their sum.
        surveyed = next(g for g in COURSE if g.element_id == "tubes").plane_point[0]
        self.path.replan("tubes", (0.10, 0.0, 0.0), t=0.0)
        self.path.replan("tubes", (0.20, 0.0, 0.0), t=0.0)
        i = self.path.gate_index["tubes"]
        self.assertAlmostEqual(self.path.segments[i].start[0], surveyed + 0.20)

    def test_an_unchanged_offset_does_not_rebuild_the_path(self):
        # Rebuilding re-solves every link's duration on a search ladder, ~17 ms.
        # A corrector republishing a settled offset at 10 Hz would otherwise
        # spend a whole core recomputing a path that did not move.
        self.path.replan("tubes", (0.02, 0.0, 0.0), t=0.0)
        segments = self.path.segments
        self.assertTrue(self.path.replan("tubes", (0.02, 0.0, 0.0), t=0.0))
        self.assertIs(self.path.segments, segments)

    def test_a_changed_offset_does_rebuild(self):
        self.path.replan("tubes", (0.02, 0.0, 0.0), t=0.0)
        segments = self.path.segments
        self.path.replan("tubes", (0.05, 0.0, 0.0), t=0.0)
        self.assertIsNot(self.path.segments, segments)

    def test_an_accepted_replan_moves_the_gate_and_stays_continuous(self):
        surveyed = next(g for g in COURSE if g.element_id == "tubes").plane_point[0]
        self.path.replan("tubes", (0.20, 0.0, 0.0), t=0.0)
        i = self.path.gate_index["tubes"]
        self.assertAlmostEqual(self.path.segments[i].start[0], surveyed + 0.20)
        for t in self.path.starts[1:]:
            before = self.path.evaluate(t - 1e-6)[1]
            after = self.path.evaluate(t + 1e-6)[1]
            self.assertLess(dist(before, after), 1e-3)


class TestDegenerateLinks(unittest.TestCase):
    """Gate segments that meet leave no room for the link between them."""

    def test_the_surveyed_course_is_clear(self):
        # Obstacles sit 1.0 m apart in the arena, so a 0.5 m half-length would
        # leave every link zero room. 0.3 m is what makes the lane flyable.
        self.assertEqual(CircuitPath(COURSE).degenerate, [])

    def test_a_half_metre_half_length_would_close_the_lane(self):
        tight = [Gate(g.element_id, g.plane_point, g.direction, 1.0,
                      1.0 if g.element_id == "bars_blue" else 0.5) for g in COURSE]
        self.assertTrue(CircuitPath(tight).degenerate)

    def test_a_well_spaced_course_reports_none(self):
        roomy = [
            Gate("a", (0.0, 0.0, 1.2), (0, 1, 0), 1.0),
            Gate("b", (0.0, 4.0, 1.4), (0, 1, 0), 1.0),
        ]
        self.assertEqual(CircuitPath(roomy).degenerate, [])

    def test_overlapping_gates_report_a_negative_gap(self):
        tight = [
            Gate("a", (0.0, 0.0, 1.2), (0, 1, 0), 1.0),
            Gate("b", (0.0, 0.8, 1.4), (0, 1, 0), 1.0),
        ]
        degenerate = CircuitPath(tight).degenerate
        self.assertEqual(len(degenerate), 1)
        self.assertLess(degenerate[0][2], 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
