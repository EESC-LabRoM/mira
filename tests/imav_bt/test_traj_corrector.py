#!/usr/bin/env python3
"""Capture-stamp lookup, outlier rejection, clamping, and freeze on dropout."""

import math
import unittest

from imav_bt.traj_gen.corrector import Corrector, PoseBuffer, to_map

YAW = math.pi / 2                      # flying up the lane at +y
GATE = (0.0, 0.0, 1.20)
TRUTH = {"win_1": GATE}


class Flight:
    """A drone closing on the gate, with poses arriving as time advances.

    Poses are pushed up to the current instant only, never ahead of it, so the
    buffer window is exercised the way it is in flight rather than pre-filled.
    """

    def __init__(self, corrector, speed=1.0, y0=-4.0, step=0.02):
        self.c, self.speed, self.y0, self.step = corrector, speed, y0, step
        self.t = 0.0
        self.c.push_pose(0.0, self.pose_at(0.0), YAW)

    def pose_at(self, t):
        return (0.0, self.y0 + self.speed * t, 1.20)

    def advance_to(self, t):
        while self.t + self.step <= t + 1e-9:
            self.t += self.step
            self.c.push_pose(self.t, self.pose_at(self.t), YAW)
        return self

    def detect(self, t_capture, gate_actual=GATE, latency=0.035):
        """Capture at t_capture, deliver it `latency` later."""
        self.advance_to(t_capture)
        body = _body_of(gate_actual, (self.pose_at(t_capture), YAW))
        self.advance_to(t_capture + latency)
        return self.c.update("win_1", t_capture, body)


class TestPoseBuffer(unittest.TestCase):
    def test_interpolates_between_samples(self):
        b = PoseBuffer()
        b.push(0.0, (0, 0, 0), 0.0)
        b.push(1.0, (0, 2, 0), 0.0)
        xyz, _ = b.at(0.25)
        self.assertAlmostEqual(xyz[1], 0.5)

    def test_returns_nothing_outside_the_window(self):
        b = PoseBuffer()
        b.push(1.0, (0, 0, 0), 0.0)
        b.push(2.0, (0, 1, 0), 0.0)
        self.assertIsNone(b.at(0.5))
        self.assertIsNone(b.at(2.5))

    def test_yaw_interpolation_takes_the_short_way_round(self):
        b = PoseBuffer()
        b.push(0.0, (0, 0, 0), math.radians(179))
        b.push(1.0, (0, 0, 0), math.radians(-179))
        _, yaw = b.at(0.5)
        self.assertAlmostEqual(abs(yaw), math.pi, places=2)


class TestCaptureStamp(unittest.TestCase):
    """The reason poses are buffered at all."""

    def test_a_perfect_detection_yields_no_offset(self):
        c = Corrector(TRUTH)
        self.assertIsNone(Flight(c).detect(0.5))
        for v in c.offset_of("win_1"):
            self.assertAlmostEqual(v, 0.0, places=6)

    def test_using_the_arrival_pose_instead_would_invent_an_offset(self):
        # 35 ms of pipeline at 1 m/s is 35 mm of drone travel. Looking the pose
        # up at arrival rather than capture spends that straight out of the
        # margin, so this test states the size of the error being avoided.
        capture, latency = 0.50, 0.035
        c = Corrector(TRUTH)
        f = Flight(c)
        f.detect(capture, latency=latency)
        correct = c.offset_of("win_1")

        wrong = Corrector(TRUTH)
        g = Flight(wrong)
        g.advance_to(capture)
        body = _body_of(GATE, (g.pose_at(capture), YAW))
        # Advance past the arrival stamp so the lookup succeeds: the point is
        # the offset it invents, not a rejection.
        g.advance_to(capture + latency + 0.1)
        self.assertIsNone(wrong.update("win_1", capture + latency, body))
        naive = wrong.offset_of("win_1")

        self.assertAlmostEqual(math.dist(correct, (0, 0, 0)), 0.0, places=6)
        self.assertAlmostEqual(math.dist(naive, (0, 0, 0)), 0.035, places=3)

    def test_a_stamp_outside_the_buffer_is_dropped_not_guessed(self):
        c = Corrector(TRUTH)
        Flight(c).advance_to(4.0)
        self.assertEqual(c.update("win_1", 0.1, (2.0, 0.0, 0.0)), "stale_pose")
        self.assertEqual(c.state["win_1"].accepted, 0)


class TestOffsetEstimation(unittest.TestCase):
    def setUp(self):
        self.c = Corrector(TRUTH)
        self.f = Flight(self.c)

    def _feed(self, t, gate_actual):
        return self.f.detect(t, gate_actual)

    def test_it_converges_on_a_real_displacement(self):
        moved = (0.12, 0.0, 0.0)
        t = 0.5
        while t < 2.5:
            self._feed(t, (GATE[0] + moved[0], GATE[1], GATE[2]))
            t += 0.05
        self.assertAlmostEqual(self.c.offset_of("win_1")[0], 0.12, places=2)

    def test_an_outlier_is_rejected_and_counted(self):
        self._feed(0.5, GATE)
        self.assertEqual(self._feed(0.6, (GATE[0] + 1.5, GATE[1], GATE[2])), "outlier")
        self.assertEqual(self.c.state["win_1"].outliers, 1)
        self.assertAlmostEqual(self.c.offset_of("win_1")[0], 0.0, places=6)

    def test_a_burst_of_outliers_never_moves_the_offset(self):
        self._feed(0.5, GATE)
        t = 0.55
        while t < 1.5:
            self._feed(t, (GATE[0] + 2.0, GATE[1], GATE[2]))
            t += 0.05
        self.assertGreater(self.c.state["win_1"].outliers, 15)
        self.assertAlmostEqual(self.c.offset_of("win_1")[0], 0.0, places=6)

    def test_the_offset_is_clamped(self):
        # Seeded inside the clamp, then the truth moves beyond it -- survey
        # error first, drift on top. Each reading is within the outlier gate of
        # the last estimate, so the filter follows and the clamp is what stops
        # it. Seeding straight at 0.50 would be refused as implausible, and a
        # ramp fast enough to outrun the filter trips the gate instead; both
        # are other tests.
        c = Corrector(TRUTH, clamp=0.30)
        f = Flight(c)
        f.detect(0.5, (GATE[0] + 0.25, GATE[1], GATE[2]))
        t = 0.55
        while t < 4.0:
            f.detect(t, (GATE[0] + 0.50, GATE[1], GATE[2]))
            t += 0.05
        self.assertAlmostEqual(c.offset_of("win_1")[0], 0.30, places=6)


class TestOrdering(unittest.TestCase):
    """A capture stamp older than the last one folded in is not usable."""

    def test_an_out_of_order_detection_is_refused(self):
        # The filter gain is proportional to elapsed time, so a negative dt
        # would walk the estimate away from the measurement.
        c = Corrector(TRUTH)
        f = Flight(c)
        f.detect(1.00, (GATE[0] + 0.10, GATE[1], GATE[2]))
        before = c.offset_of("win_1")
        f.advance_to(1.20)
        body = _body_of((GATE[0] + 0.20, GATE[1], GATE[2]), (f.pose_at(0.90), YAW))
        self.assertEqual(c.update("win_1", 0.90, body), "out_of_order")
        self.assertEqual(c.offset_of("win_1"), before)

    def test_it_is_counted_so_a_reordering_link_is_visible(self):
        c = Corrector(TRUTH)
        f = Flight(c)
        f.detect(1.00, GATE)
        f.advance_to(1.20)
        for stamp in (0.95, 0.90, 0.85):
            c.update("win_1", stamp, _body_of(GATE, (f.pose_at(stamp), YAW)))
        self.assertEqual(c.state["win_1"].outliers, 3)


class TestSeedAndRecovery(unittest.TestCase):
    """One bad detection must not be able to lock the filter out."""

    def test_an_implausible_seed_is_refused_rather_than_clamped(self):
        # Clamping it instead would bake a wrong value in as the reference the
        # outlier gate is then measured against.
        c = Corrector(TRUTH, clamp=0.30)
        self.assertEqual(Flight(c).detect(0.5, (GATE[0] + 0.9, GATE[1], GATE[2])),
                         "implausible_seed")
        self.assertEqual(c.state["win_1"].accepted, 0)
        self.assertEqual(c.offset_of("win_1"), (0.0, 0.0, 0.0))

    def test_good_detections_after_a_refused_seed_still_work(self):
        c = Corrector(TRUTH, clamp=0.30)
        f = Flight(c)
        f.detect(0.5, (GATE[0] + 0.9, GATE[1], GATE[2]))
        t = 0.6
        while t < 2.5:
            f.detect(t, (GATE[0] + 0.10, GATE[1], GATE[2]))
            t += 0.05
        self.assertAlmostEqual(c.offset_of("win_1")[0], 0.10, places=2)

    def test_a_bad_seed_inside_the_clamp_does_not_lock_it_out(self):
        # The case the first version deadlocked on: gate tighter than clamp, so
        # a plausible-but-wrong seed refuses every correct detection after it.
        c = Corrector(TRUTH, outlier_gate=0.10, clamp=0.30, reseed_after=10)
        f = Flight(c)
        f.detect(0.5, (GATE[0] + 0.28, GATE[1], GATE[2]))
        self.assertAlmostEqual(c.offset_of("win_1")[0], 0.28, places=2)
        t = 0.6
        while t < 4.0:
            f.detect(t, GATE)
            t += 0.05
        self.assertAlmostEqual(c.offset_of("win_1")[0], 0.0, places=2)

    def test_it_reseeds_only_after_a_sustained_run_of_rejections(self):
        # A handful of outliers in a good stream must not throw the estimate
        # away; that is the whole point of having a gate.
        c = Corrector(TRUTH, outlier_gate=0.10, reseed_after=10)
        f = Flight(c)
        t = 0.5
        while t < 1.5:
            f.detect(t, (GATE[0] + 0.05, GATE[1], GATE[2]))
            t += 0.05
        held = c.offset_of("win_1")[0]
        for k in range(5):
            f.detect(1.5 + k * 0.05, (GATE[0] + 0.9, GATE[1], GATE[2]))
        self.assertEqual(c.state["win_1"].consecutive_outliers, 5)
        self.assertAlmostEqual(c.offset_of("win_1")[0], held, places=6)


class TestFreezeOnDropout(unittest.TestCase):
    """The issue's done-when: hold through a dropout, do not drift back."""

    def setUp(self):
        self.c = Corrector(TRUTH)
        self.f = Flight(self.c)
        t = 0.5
        while t < 2.5:
            self.f.detect(t, (GATE[0] + 0.15, GATE[1], GATE[2]))
            t += 0.05
        self.held = self.c.offset_of("win_1")

    def test_the_offset_holds_through_a_long_dropout(self):
        for now in (3.0, 4.0, 5.0, 6.0):
            self.c.tick(now)
        self.assertEqual(self.c.offset_of("win_1"), self.held)

    def test_it_is_marked_frozen_rather_than_silently_stale(self):
        self.c.tick(2.49)
        self.assertFalse(self.c.state["win_1"].frozen)
        self.c.tick(4.0)
        self.assertTrue(self.c.state["win_1"].frozen)

    def test_a_new_detection_thaws_it(self):
        self.c.tick(4.0)
        self.f.detect(4.5, (GATE[0] + 0.15, GATE[1], GATE[2]))
        self.assertFalse(self.c.state["win_1"].frozen)

    def test_freezing_is_not_decay(self):
        # Decaying to zero would pull the drone back onto the uncorrected
        # position, which is the one already known to be wrong.
        self.c.tick(6.0)
        self.assertGreater(abs(self.c.offset_of("win_1")[0]), 0.10)


def _body_of(gate_map, pose):
    """Where a detector standing at `pose` would report `gate_map`."""
    (px, py, pz), yaw = pose
    dx, dy, dz = gate_map[0] - px, gate_map[1] - py, gate_map[2] - pz
    c, s = math.cos(yaw), math.sin(yaw)
    return (dx * c + dy * s, -dx * s + dy * c, dz)


class TestRoundTrip(unittest.TestCase):
    def test_to_map_inverts_the_detector_projection(self):
        pose = ((1.0, -2.0, 1.2), math.radians(37))
        body = _body_of(GATE, pose)
        back = to_map(pose[0], pose[1], body)
        for a, b in zip(back, GATE):
            self.assertAlmostEqual(a, b, places=9)


if __name__ == "__main__":
    unittest.main(verbosity=2)
