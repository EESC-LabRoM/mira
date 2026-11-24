#!/usr/bin/env python3
import unittest

import numpy as np

from baby_counter.model import associate, decode, iou, tally


def sweep(tracks, frames, iou_min=0.5):
    for boxes, scores in frames:
        associate(tracks, np.asarray(boxes, np.float32).reshape(-1, 4), np.asarray(scores), iou_min)
    return tracks


class TestAssociation(unittest.TestCase):
    def test_same_doll_across_frames_counts_once(self):
        drifting = [([[10, 10, 50, 50]], [0.9]), ([[12, 11, 52, 51]], [0.8]), ([[14, 12, 54, 52]], [0.85])]
        tracks = sweep([], drifting)
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracks[0]["hits"], 3)
        self.assertAlmostEqual(tracks[0]["score"], 0.9)

    def test_three_dolls_held_apart(self):
        boxes = [[10, 10, 50, 50], [100, 10, 140, 50], [200, 10, 240, 50]]
        tracks = sweep([], [(boxes, [0.9, 0.8, 0.7])] * 4)
        self.assertEqual(tally(tracks, 2), (3, 0.7))

    def test_two_detections_in_one_frame_never_share_a_track(self):
        overlapping = [[10, 10, 50, 50], [12, 12, 52, 52]]
        tracks = sweep([], [(overlapping, [0.9, 0.8])])
        self.assertEqual(len(tracks), 2)

    def test_single_frame_blip_is_not_a_doll(self):
        tracks = sweep([], [([[10, 10, 50, 50]], [0.9])] * 3 + [([[300, 300, 340, 340]], [0.4])])
        self.assertEqual(tally(tracks, 2), (1, 0.9))

    def test_empty_sweep_counts_nothing(self):
        self.assertEqual(tally(sweep([], [([], [])]), 2), (0, 0.0))


class TestGeometry(unittest.TestCase):
    def test_iou_of_identical_boxes_is_one(self):
        box = np.array([0.0, 0.0, 10.0, 10.0])
        np.testing.assert_allclose(iou(box, box[None]), [1.0], atol=1e-4)

    def test_disjoint_boxes_do_not_overlap(self):
        box = np.array([0.0, 0.0, 10.0, 10.0])
        np.testing.assert_allclose(iou(box, np.array([[20.0, 20.0, 30.0, 30.0]])), [0.0])

    def test_iou_against_no_tracks_is_empty(self):
        self.assertEqual(len(iou(np.array([0.0, 0.0, 1.0, 1.0]), np.zeros((0, 4)))), 0)


class TestDecode(unittest.TestCase):
    def test_rgb_passes_through_and_bgr_is_swapped(self):
        pixel = bytes([10, 20, 30])
        np.testing.assert_array_equal(decode(pixel, 1, 1, "rgb8")[0, 0], [10, 20, 30])
        np.testing.assert_array_equal(decode(pixel, 1, 1, "bgr8")[0, 0], [30, 20, 10])


if __name__ == "__main__":
    unittest.main(verbosity=2)
