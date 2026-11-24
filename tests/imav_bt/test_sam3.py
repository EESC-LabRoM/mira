#!/usr/bin/env python3
"""SAM3 helper post-processing, against an engine that returns known logits.

The engine itself is built on the Jetson and cannot run here, so what is
pinned is the maths the Embedl reference numbers depend on: presence-modulated
scores, the 0.30 threshold, cxcywh boxes scaled into pixels and the
class-agnostic NMS that stops two prompts counting one disc twice.
"""

import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from imav_bt import disc_align  # noqa: E402
from imav_bt.sam3 import Sam3  # noqa: E402

QUERIES = 4
MASK_SIDE = 64


def logit(p):
    return math.log(p / (1 - p))


class FakeEngine:
    """Returns one queued output per infer() call, like a fixed-shape engine."""

    input_size = 924

    def __init__(self, outputs):
        self.outputs = list(outputs)
        self.feeds = []

    def infer(self, feeds):
        self.feeds.append(feeds)
        return self.outputs.pop(0)


def engine_output(items, presence=0.99):
    """items: (score, cx, cy, w, h) in normalized image coordinates."""
    out = {
        "pred_logits": np.full((1, QUERIES, 1), logit(0.01), dtype=np.float32),
        "pred_boxes": np.zeros((1, QUERIES, 4), dtype=np.float32),
        "pred_masks": np.full((1, QUERIES, MASK_SIDE, MASK_SIDE), -10.0, dtype=np.float32),
        "presence_logit_dec": np.array([[logit(presence)]], dtype=np.float32),
    }
    for i, (score, cx, cy, w, h) in enumerate(items):
        out["pred_logits"][0, i, 0] = logit(score)
        out["pred_boxes"][0, i] = (cx, cy, w, h)
        lo = int((cy - h / 2) * MASK_SIDE), int((cx - w / 2) * MASK_SIDE)
        hi = int((cy + h / 2) * MASK_SIDE), int((cx + w / 2) * MASK_SIDE)
        out["pred_masks"][0, i, lo[0] : hi[0], lo[1] : hi[1]] = 10.0
    return out


class TestSam3(unittest.TestCase):
    def setUp(self):
        self.image = np.zeros((480, 640, 3), dtype=np.uint8)
        self.prompts = {
            "circles": np.zeros((1, 32), dtype=np.int64),
            "brown circles": np.ones((1, 32), dtype=np.int64),
        }

    def test_threshold_and_pixel_boxes(self):
        engine = FakeEngine([engine_output([(0.9, 0.5, 0.5, 0.1, 0.1), (0.2, 0.2, 0.2, 0.1, 0.1)])])
        found = Sam3(engine, self.prompts).detect(self.image, ["circles"])
        self.assertEqual(len(found), 1)
        self.assertAlmostEqual(found[0].score, 0.9 * 0.99, places=3)
        self.assertEqual(found[0].prompt, "circles")
        x0, y0, x1, y1 = found[0].box
        self.assertAlmostEqual(x0, 0.45 * 640, places=2)
        self.assertAlmostEqual(y1, 0.55 * 480, places=2)
        self.assertEqual(found[0].mask.shape, (480, 640))

    def test_presence_logit_modulates_the_score(self):
        engine = FakeEngine([engine_output([(0.9, 0.5, 0.5, 0.1, 0.1)], presence=0.2)])
        self.assertEqual(Sam3(engine, self.prompts).detect(self.image, ["circles"]), [])

    def test_two_prompts_on_one_disc_count_once(self):
        box = (0.92, 0.5, 0.5, 0.1, 0.1)
        engine = FakeEngine([engine_output([box]), engine_output([(0.80, 0.5, 0.5, 0.1, 0.1)])])
        found = Sam3(engine, self.prompts).detect(self.image, ["circles", "brown circles"])
        self.assertEqual([d.prompt for d in found], ["circles"])
        self.assertEqual([tuple(f) for f in engine.feeds[0]["tokenized_text"]],
                         [tuple(self.prompts["circles"][0])])

    def test_distinct_discs_survive_nms(self):
        engine = FakeEngine(
            [engine_output([(0.9, 0.3, 0.5, 0.1, 0.1), (0.8, 0.7, 0.5, 0.1, 0.1)])]
        )
        found = Sam3(engine, self.prompts).detect(self.image, ["circles"])
        self.assertEqual(len(found), 2)

    def test_candidates_yield_a_bearing_and_a_size_range(self):
        """A 0.080 m disc spanning 0.1 of a 640 px frame reads as ~0.78 m away."""
        engine = FakeEngine([engine_output([(0.9, 0.5, 0.5, 0.1, 0.1)])])
        found = Sam3(engine, self.prompts).detect(self.image, ["circles"])
        camera = np.array([[623.44714, 0.0, 251.92527], [0.0, 621.89115, 245.19095], [0.0, 0.0, 1.0]])
        (ray, size_range, score), = disc_align.candidates(found, camera, np.zeros(5), 0.080)
        self.assertAlmostEqual(float(np.linalg.norm(ray)), 1.0, places=9)
        self.assertGreater(ray[2], 0.9)
        self.assertAlmostEqual(size_range, 0.78, places=1)
        self.assertAlmostEqual(score, 0.9 * 0.99, places=3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
