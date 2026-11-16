#!/usr/bin/env python3
"""The noise model, and the field-of-view behaviour it exists to reproduce."""

import math
import unittest

from gt_gate_detector.model import (Config, Detector, Gate, confirmation_limit,
                                    geometry, in_lidar_band, to_body)

# Flying up the lane at +y, so body-forward is map +y and yaw is +90 degrees.
YAW = math.pi / 2


class TestFrames(unittest.TestCase):
    def test_forward_is_along_the_lane(self):
        f, l, u = to_body((0, 0, 1), YAW, (0, 2, 1))
        self.assertAlmostEqual(f, 2.0)
        self.assertAlmostEqual(l, 0.0)
        self.assertAlmostEqual(u, 0.0)

    def test_left_is_negative_x_when_flying_up_the_lane(self):
        _, l, _ = to_body((0, 0, 1), YAW, (-0.35, 2, 1))
        self.assertAlmostEqual(l, 0.35)

    def test_elevation_is_measured_off_the_horizon(self):
        _, elev, _ = geometry((0, 0, 0), YAW, (0, 1, 1))
        self.assertAlmostEqual(math.degrees(elev), 45.0)


class TestLidarBand(unittest.TestCase):
    """The upper limit is what makes confirmation something you lose."""

    def setUp(self):
        self.cfg = Config(min_range=0.5, max_range=6.0)

    def test_a_target_above_the_drone_is_lost_as_it_gets_closer(self):
        # The blue bars: undersides at 0.40, drone crossing at 0.20.
        above = 0.20
        limit = confirmation_limit(above, self.cfg)
        far = (0.0, -limit - 0.5, 0.20)
        near = (0.0, -limit + 0.3, 0.20)
        self.assertTrue(in_lidar_band(far, YAW, (0.0, 0.0, 0.40), self.cfg)[0])
        self.assertFalse(in_lidar_band(near, YAW, (0.0, 0.0, 0.40), self.cfg)[0])

    def test_the_limit_matches_the_geometry(self):
        # 200 mm above the drone against a 7 degree upper limit. The plan quotes
        # 1.63 m for this case, arrived at independently.
        self.assertAlmostEqual(confirmation_limit(0.20, self.cfg), 1.629, places=3)

    def test_a_target_below_the_drone_never_hits_the_upper_limit(self):
        self.assertIsNone(confirmation_limit(-0.5, self.cfg))

    def test_losing_it_upward_is_reported_as_such(self):
        ok, _, _, why = in_lidar_band((0, -0.6, 0.2), YAW, (0, 0, 0.4), self.cfg)
        self.assertFalse(ok)
        self.assertEqual(why, "above the upper limit")

    def test_behind_the_drone_is_not_in_the_frontal_sector(self):
        ok, _, _, why = in_lidar_band((0, 2.0, 1.0), YAW, (0, 0, 1.0), self.cfg)
        self.assertFalse(ok)
        self.assertEqual(why, "outside the frontal sector")


class TestNoise(unittest.TestCase):
    def setUp(self):
        self.gates = [Gate("win_1", (0.0, 0.0, 1.2))]

    def det(self, **kw):
        return Detector(self.gates, Config(**kw))

    def test_a_clean_detector_returns_ground_truth(self):
        d = self.det(sigma_xyz=(0, 0, 0))
        (eid, pos, _, _), = d.vision((0.0, -2.0, 1.2), YAW)
        self.assertEqual(eid, "win_1")
        self.assertAlmostEqual(pos[0], 2.0)
        self.assertAlmostEqual(pos[1], 0.0)

    def test_noise_has_the_requested_spread(self):
        d = self.det(sigma_xyz=(0.02, 0.02, 0.03), seed=7)
        xs = [d.vision((0.0, -2.0, 1.2), YAW)[0][1][0] for _ in range(4000)]
        mean = sum(xs) / len(xs)
        sd = math.sqrt(sum((v - mean) ** 2 for v in xs) / len(xs))
        self.assertAlmostEqual(mean, 2.0, delta=0.002)
        self.assertAlmostEqual(sd, 0.02, delta=0.002)

    def test_dropout_removes_roughly_the_requested_share(self):
        d = self.det(dropout_rate=0.5, seed=3)
        seen = sum(1 for _ in range(2000) if d.vision((0.0, -2.0, 1.2), YAW))
        self.assertAlmostEqual(seen / 2000, 0.5, delta=0.03)

    def test_outliers_land_far_outside_the_gate(self):
        d = self.det(sigma_xyz=(0.02, 0.02, 0.02), outlier_rate=1.0,
                     outlier_sigma=0.5, seed=11)
        errs = [abs(d.vision((0.0, -2.0, 1.2), YAW)[0][1][0] - 2.0) for _ in range(400)]
        self.assertGreater(sum(e > 0.1 for e in errs) / len(errs), 0.7)

    def test_out_of_range_produces_nothing(self):
        d = self.det(min_range=1.0, max_range=4.0)
        self.assertEqual(d.vision((0.0, -9.0, 1.2), YAW), [])
        self.assertEqual(d.vision((0.0, -0.2, 1.2), YAW), [])

    def test_the_same_seed_replays_the_same_run(self):
        a = self.det(seed=42).vision((0.0, -2.0, 1.2), YAW)
        b = self.det(seed=42).vision((0.0, -2.0, 1.2), YAW)
        self.assertEqual(a, b)

    def test_confidence_falls_off_with_range(self):
        d = self.det(sigma_xyz=(0, 0, 0))
        near = d.vision((0.0, -1.2, 1.2), YAW)[0][3]
        far = d.vision((0.0, -3.8, 1.2), YAW)[0][3]
        self.assertGreater(near, far)


class TestLidarStream(unittest.TestCase):
    def test_lidar_carries_no_noise(self):
        gates = [Gate("bars_blue", (0.0, 0.0, 0.40))]
        d = Detector(gates, Config(sigma_xyz=(0.5, 0.5, 0.5), min_range=0.5))
        (eid, body, rng, _), = d.lidar((0.0, -2.0, 0.20), YAW)
        self.assertEqual(eid, "bars_blue")
        self.assertAlmostEqual(body[0], 2.0)
        self.assertAlmostEqual(rng, math.hypot(2.0, 0.2))

    def test_dropout_does_not_touch_the_lidar_stream(self):
        gates = [Gate("bars_blue", (0.0, 0.0, 0.40))]
        d = Detector(gates, Config(dropout_rate=1.0, min_range=0.5))
        self.assertEqual(d.vision((0.0, -2.0, 0.20), YAW), [])
        self.assertEqual(len(d.lidar((0.0, -2.0, 0.20), YAW)), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
