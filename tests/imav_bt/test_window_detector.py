#!/usr/bin/env python3
import unittest

import cv2
import numpy as np

from imav_bt.window_detector import solve_translation


class TestWindowPose(unittest.TestCase):
    def test_recovers_translation_from_yolo_keypoint_order(self):
        camera = np.array([[300.0, 0.0, 160.0], [0.0, 300.0, 160.0], [0.0, 0.0, 1.0]])
        model = np.array(
            [[-0.3, -0.25, 0.0], [0.3, -0.25, 0.0], [0.3, 0.25, 0.0], [-0.3, 0.25, 0.0]],
            dtype=np.float32,
        )
        expected = np.array([0.1, -0.05, 2.0])
        image, _ = cv2.projectPoints(model, np.zeros(3), expected, camera, np.zeros(5))
        actual = solve_translation(
            0, image.reshape(4, 2)[::-1], camera, np.zeros(5), {0: (0.6, 0.5)}
        )
        np.testing.assert_allclose(actual, expected, atol=1e-5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
