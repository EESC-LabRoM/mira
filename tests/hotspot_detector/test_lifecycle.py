#!/usr/bin/env python3
import importlib.util
import os
import types
import unittest

import numpy as np

from paths import HOTSPOT

spec = importlib.util.spec_from_file_location(
    "hotspot_detector_node", os.path.join(HOTSPOT, "scripts", "hotspot_detector_node.py")
)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Sam:
    def __init__(self):
        self.calls = 0

    def detect(self, frame, prompts):
        self.calls += 1
        return []


class Logger:
    def info(self, message):
        pass

    def error(self, message):
        pass


def stamped_image(stamp):
    return types.SimpleNamespace(
        data=np.zeros((2, 2, 3), np.uint8).tobytes(),
        height=2,
        width=2,
        encoding="bgr8",
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(
                sec=int(stamp), nanosec=int(round((stamp % 1) * 1e9))
            )
        ),
    )


class TestFiltering(unittest.TestCase):
    @staticmethod
    def lid(score, x, y):
        return (None, None, score, np.array([x, y, 0.3]), None)

    def test_overlapping_masks_keep_the_stronger_crate(self):
        lids = [
            self.lid(0.6, 4.318, 0.485),
            self.lid(0.9, 4.391, 0.548),
            self.lid(0.7, 4.941, 0.361),
        ]
        kept = module.deduplicate_lids(lids, 0.25)
        self.assertEqual([lid[2] for lid in kept], [0.9, 0.7])


class TestLifecycle(unittest.TestCase):
    def detector(self):
        detector = object.__new__(module.HotspotDetector)
        detector.ready_service = None
        detector.started = False
        detector.shutdown_requested = module.Event()
        detector.sam = Sam()
        detector.k = np.eye(3)
        detector.poses = [object()]
        detector.warmup_runs = 2
        detector.warmed = 0
        detector.min_memory_mb = 0
        detector.sam3_prompts = ["black box", "box"]
        detector.masks = [object()]
        detector.masks_at = 1.0
        detector.io_group = None
        detector.get_logger = lambda: Logger()
        detector.create_service = lambda *args, **kwargs: object()
        return detector

    @staticmethod
    def image():
        return types.SimpleNamespace(
            data=np.zeros((2, 2, 3), np.uint8).tobytes(),
            height=2,
            width=2,
            encoding="bgr8",
        )

    def test_two_real_frames_warm_then_idle(self):
        detector = self.detector()
        detector.on_image(self.image())
        self.assertEqual(detector.sam.calls, 1)
        self.assertIsNone(detector.ready_service)

        detector.on_image(self.image())
        self.assertEqual(detector.sam.calls, 2)
        self.assertIsNotNone(detector.ready_service)

        detector.on_image(self.image())
        self.assertEqual(detector.sam.calls, 2)

    def test_start_requires_readiness_and_clears_warmup_state(self):
        detector = self.detector()
        response = types.SimpleNamespace(success=None, message="")
        detector.on_start(None, response)
        self.assertFalse(response.success)

        detector.ready_service = object()
        detector.on_start(None, response)
        self.assertTrue(response.success)
        self.assertEqual(detector.masks, [])
        self.assertEqual(detector.masks_at, 0.0)

    def test_the_array_frame_is_read_only_while_it_is_fresh(self):
        detector = self.detector()
        detector.max_thermal_age = 0.6
        detector.thermal = [(1.0, np.full((24, 32), 25.0, np.float32))]
        self.assertIsNotNone(detector._thermal_field(1.3))
        self.assertIsNone(detector._thermal_field(2.0))
        detector.thermal = []
        self.assertIsNone(detector._thermal_field(1.0))

    def test_moving_images_are_rejected_on_the_nearest_odometry(self):
        detector = self.detector()
        detector.started = True
        detector.ready_service = object()
        detector.warmed = detector.warmup_runs
        detector.settled_mps = 0.1
        detector.max_pose_age = 1.0
        level = np.array([0.0, 0.0, 0.0, 1.0])
        detector.poses = [
            (1.0, np.zeros(3), level, 0.02),
            (1.2, np.zeros(3), level, 0.44),
        ]
        detector.on_image(stamped_image(1.19))
        self.assertEqual(detector.masks, [])


if __name__ == "__main__":
    unittest.main()
