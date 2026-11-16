#!/usr/bin/env python3

import math
import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from hotspot_detector.model import (camera_mount, camera_rotation,  # noqa: E402
                                    cells_covered, fov_matrix,
                                    interpolate_pose, lid_pose,
                                    project_to_pixel, project_to_plane,
                                    rot_quat, score_in)

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "..", "sensors")
DOWN = os.path.join(ROOT, "camera_publisher", "Data", "calibration_down_mira.yaml")
THERMAL = os.path.join(ROOT, "thermal_cam", "Data", "calibration_thermal_mira.yaml")

LID = (0.396, 0.278)
LID_TOP_Z = 0.132
WIDTH, HEIGHT = 640, 480
FX = WIDTH / (2.0 * math.tan(math.radians(52.0) / 2.0))
K = np.array([[FX, 0.0, WIDTH / 2.0], [0.0, FX, HEIGHT / 2.0], [0.0, 0.0, 1.0]])

ARRAY = (24, 32)
K_ARRAY = fov_matrix(ARRAY, 55.0, 35.0)
AMBIENT = 25.0


def lid_corners(centre_m, yaw_deg=0.0):
    """The lid's four corners in the world, on its own plane."""
    half = np.array(LID) / 2.0
    angle = math.radians(yaw_deg)
    return [
        np.array([
            centre_m[0] + sx * half[0] * math.cos(angle)
            - sy * half[1] * math.sin(angle),
            centre_m[1] + sx * half[0] * math.sin(angle)
            + sy * half[1] * math.cos(angle),
            LID_TOP_Z,
        ])
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]


def lid_mask(centre_m, altitude, yaw_deg=0.0):
    """The crate lid as the down camera sees it from directly overhead."""
    rotation = camera_rotation(np.eye(3), camera_mount(DOWN)[1])
    origin = np.array([0.0, 0.0, altitude])
    half = np.array(LID) / 2.0
    angle = math.radians(yaw_deg)
    mask = np.zeros((HEIGHT, WIDTH), np.uint8)
    corners = []
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        dx, dy = sx * half[0], sy * half[1]
        world = np.array([
            centre_m[0] + dx * math.cos(angle) - dy * math.sin(angle),
            centre_m[1] + dx * math.sin(angle) + dy * math.cos(angle),
            0.132,
        ])
        local = np.linalg.inv(rotation) @ (world - origin)
        pixel = K @ (local / local[2])
        corners.append(pixel[:2])
    cv2.fillPoly(mask, [np.array(corners, np.int32)], 255)
    return mask, origin, rotation


class TestLidPose(unittest.TestCase):
    """PnP remains a diagnostic against the authoritative plane projection."""

    def solve(self, centre_m, altitude, yaw_deg=0.0):
        mask, origin, rotation = lid_mask(centre_m, altitude, yaw_deg)
        corners, xyz = lid_pose(mask, K, LID)
        return corners, origin + rotation @ xyz

    def test_the_crate_under_the_drone_is_solved_where_it_is(self):
        _, point = self.solve((0.0, 0.0), 3.0)
        self.assertAlmostEqual(point[0], 0.0, delta=0.05)
        self.assertAlmostEqual(point[1], 0.0, delta=0.05)
        self.assertAlmostEqual(point[2], 0.132, delta=0.10)

    def test_an_off_nadir_crate_is_not_dragged_to_the_floor_plane(self):
        """A ray to a fixed plane puts a crate seen off-nadir past its own
        far edge. Solving the lid instead keeps it on the crate."""
        _, point = self.solve((0.9, -0.6), 3.0)
        self.assertAlmostEqual(point[0], 0.9, delta=0.08)
        self.assertAlmostEqual(point[1], -0.6, delta=0.08)

    def test_a_turned_crate_solves_to_the_same_centre(self):
        _, point = self.solve((0.5, 0.4), 2.0, yaw_deg=35.0)
        self.assertAlmostEqual(point[0], 0.5, delta=0.08)
        self.assertAlmostEqual(point[1], 0.4, delta=0.08)

    def test_an_empty_mask_is_not_a_crate(self):
        self.assertIsNone(lid_pose(np.zeros((HEIGHT, WIDTH), np.uint8), K, LID))


class TestProjection(unittest.TestCase):
    def test_ray_hits_the_lid_plane(self):
        mask, origin, rotation = lid_mask((0.9, -0.6), 3.0)
        corners, _ = lid_pose(mask, K, LID)
        point = project_to_plane(corners.mean(axis=0), K, origin, rotation, 0.132)
        self.assertAlmostEqual(point[0], 0.9, delta=0.03)
        self.assertAlmostEqual(point[1], -0.6, delta=0.03)
        self.assertAlmostEqual(point[2], 0.132)

    def test_ray_away_from_plane_is_rejected(self):
        point = project_to_plane(
            (WIDTH / 2.0, HEIGHT / 2.0), K, np.array([0.0, 0.0, 3.0]),
            np.eye(3), 0.132,
        )
        self.assertIsNone(point)

    def test_pose_is_interpolated_at_image_time(self):
        poses = [
            (1.0, np.array([0.0, 0.0, 2.0]), np.array([0.0, 0.0, 0.0, 1.0])),
            (1.2, np.array([0.2, 0.0, 2.0]), np.array([0.0, 0.0, 0.0, 1.0])),
        ]
        xyz, rotation, age = interpolate_pose(poses, 1.1, 0.15)
        np.testing.assert_allclose(xyz, [0.1, 0.0, 2.0])
        np.testing.assert_allclose(rotation, np.eye(3))
        self.assertAlmostEqual(age, 0.1)

    def test_stale_pose_is_rejected(self):
        poses = [
            (1.0, np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0])),
        ]
        self.assertIsNone(interpolate_pose(poses, 1.2, 0.15))


class TestScore(unittest.TestCase):
    """The crate is found in the down camera and read in the array, so it is
    carried between them through the world rather than resized."""

    def setUp(self):
        self.rotation = camera_rotation(np.eye(3), camera_mount(THERMAL)[1])
        self.origin = np.array([0.0, 0.0, 1.0])

    def cells(self, centre_m, yaw_deg=0.0):
        return cells_covered(lid_corners(centre_m, yaw_deg), K_ARRAY,
                             self.origin, self.rotation, ARRAY)

    def field(self, source_m=None, degc=60.0, radius=1):
        field = np.full(ARRAY, AMBIENT, np.float32)
        if source_m is None:
            return field
        pixel = project_to_pixel(np.array([*source_m, LID_TOP_Z]), K_ARRAY,
                                 self.origin, self.rotation)
        cv2.circle(field, tuple(np.round(pixel).astype(int)), radius, degc, -1)
        return field

    def test_a_crate_under_the_drone_lands_well_inside_the_array(self):
        cells = self.cells((0.0, 0.0))
        rows, columns = np.nonzero(cells)
        self.assertGreater(cells.sum() / 255, 40)
        self.assertAlmostEqual(rows.mean(), ARRAY[0] / 2.0, delta=4.0)
        self.assertAlmostEqual(columns.mean(), ARRAY[1] / 2.0, delta=4.0)

    def test_a_crate_outside_the_array_covers_nothing(self):
        """The down camera sees wider than the array, so a latched crate is
        not always one that can be read."""
        self.assertFalse(self.cells((0.0, 0.9)).any())

    def test_a_crate_the_array_cannot_read_scores_nothing(self):
        self.assertEqual(score_in(self.field((0.0, 0.0)), self.cells((0.0, 0.9))), 0.0)

    def test_the_score_is_the_rise_over_the_frame_in_degrees(self):
        field = self.field((0.0, 0.0), degc=60.0, radius=2)
        self.assertAlmostEqual(score_in(field, self.cells((0.0, 0.0))),
                               60.0 - AMBIENT, delta=0.5)

    def test_the_source_belongs_to_the_crate_it_sits_on(self):
        field = self.field((0.18, 0.0))
        self.assertGreater(score_in(field, self.cells((0.18, 0.0))), 20.0)
        self.assertLess(score_in(field, self.cells((-0.25, 0.0))), 1.0)

    def test_heat_beside_a_turned_crate_is_not_its_score(self):
        """A rotated crate's bounding box is mostly floor. Selecting cells by
        the crate's own corners keeps a hot floor out of its reading."""
        beside = score_in(self.field((0.30, 0.22)), self.cells((0.0, 0.0), 45.0))
        inside = score_in(self.field((0.0, 0.0)), self.cells((0.0, 0.0), 45.0))
        self.assertLess(beside, 1.0)
        self.assertGreater(inside, 20.0)

    def test_one_hot_cell_alone_cannot_carry_the_reading(self):
        """A stuck cell on this array reads tens of degrees off, so the score
        averages the hottest cells instead of taking the peak."""
        field = np.full(ARRAY, AMBIENT, np.float32)
        field[ARRAY[0] // 2, ARRAY[1] // 2] = 90.0
        cells = self.cells((0.0, 0.0))
        self.assertGreater(score_in(field, cells, count=1), 60.0)
        self.assertLess(score_in(field, cells, count=3), 25.0)

    def test_a_cold_frame_has_nothing_above_its_floor(self):
        self.assertEqual(score_in(self.field(), self.cells((0.0, 0.0))), 0.0)


class TestAttitude(unittest.TestCase):
    def test_the_projection_follows_roll_and_pitch(self):
        """Yaw-only projection put the drop metres off when the drone tilted."""
        mount = camera_mount(DOWN)[1]
        level = camera_rotation(np.eye(3), mount)
        half = math.radians(5.0) / 2.0
        tilted = camera_rotation(
            rot_quat(math.cos(half), math.sin(half), 0.0, 0.0), mount
        )
        ray = np.array([0.0, 0.0, 1.0])
        self.assertGreater(np.linalg.norm(level @ ray - tilted @ ray), 0.05)

    def test_down_camera_axes_match_the_upside_down_installation(self):
        rotation = camera_rotation(np.eye(3), camera_mount(DOWN)[1])
        np.testing.assert_allclose(rotation @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0],
                                   atol=1e-12)
        nose, side, down = rotation @ [0.0, 0.0, 1.0]
        self.assertAlmostEqual(side, 0.0, places=12)
        self.assertGreater(nose, 0.0)
        self.assertLess(down, -0.99)

    def test_the_thermal_mount_is_a_valid_right_handed_rotation(self):
        """A mirrored readout cannot be absorbed into the mount; it is flipped
        in the node, so the extrinsic stays a proper rotation."""
        down_xyz, down_rot = camera_mount(DOWN)
        thermal_xyz, thermal_rot = camera_mount(THERMAL)
        for rotation in (down_rot, thermal_rot):
            self.assertAlmostEqual(float(np.linalg.det(rotation)), 1.0, places=9)
            np.testing.assert_allclose(rotation @ rotation.T, np.eye(3), atol=1e-12)
        self.assertEqual(thermal_xyz[2], down_xyz[2])
        self.assertLess(np.linalg.norm(thermal_xyz[:2] - down_xyz[:2]), 0.05)

    def test_the_thermal_mount_leans_to_the_right(self):
        rotation = camera_rotation(np.eye(3), camera_mount(THERMAL)[1])
        nose, side, down = rotation @ [0.0, 0.0, 1.0]
        self.assertAlmostEqual(nose, 0.0, places=12)
        self.assertLess(side, 0.0)
        self.assertLess(down, -0.99)


if __name__ == "__main__":
    unittest.main(verbosity=2)
