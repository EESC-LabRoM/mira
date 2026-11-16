#!/usr/bin/env python3
"""Copper-disc alignment: the world agrees with the survey, a mask becomes the disc."""

import math
import os
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(
    1, os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../sim/imav_arena"))
)

import yaml  # noqa: E402

from imav_arena.airframe import camera_mount  # noqa: E402
from imav_bt import disc_align  # noqa: E402
from imav_bt.trees.mission4_turbine import tip_m  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), "../config/missions.yaml")
ARENA = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../sim/imav_arena"))
MIRA = os.path.join(ARENA, "..", "..", "adapters", "sensors", "camera_publisher", "Data", "calibration_front_mira.yaml")
K = np.array([[623.44714, 0.0, 251.92527], [0.0, 621.89115, 245.19095], [0.0, 0.0, 1.0]])
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)


def rotation(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def sdf_pose(text):
    v = [float(x) for x in text.split()]
    return np.array(v[:3]), rotation(*v[3:6])


def world_disc_faces():
    world = ET.parse(os.path.join(ARENA, "phase4.sdf")).getroot().find("world")
    include = next(i for i in world.findall("include") if i.findtext("name") == "wind_blade")
    t_world, r_world = sdf_pose(include.findtext("pose"))
    model = ET.parse(os.path.join(ARENA, "models", "wind_blade", "model.sdf")).getroot()
    blade = model.find("model/link[@name='blade_link']")
    t_blade, r_blade = sdf_pose(blade.findtext("pose"))
    faces = []
    for visual in blade.findall("visual"):
        if visual.get("name").startswith("v_disc"):
            centre = t_world + r_world @ (t_blade + r_blade @ sdf_pose(visual.findtext("pose"))[0])
            half = float(visual.findtext("geometry/cylinder/length")) / 2
            faces.append(centre - (half, 0.0, 0.0))
    return faces


class TestDisc(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(CONFIG) as stream:
            cls.disc = np.array(yaml.safe_load(stream)["missions"]["mission4"]["disc_m"])
        tip = np.array(tip_m(0.10))
        base = np.array((0.0, cls.disc[1] - tip[1], cls.disc[2] - tip[2]))
        cls.t_cam = base + np.array(camera_mount("front")[0])
        cls.r_cam = rotation(*OPTICAL_RPY)

    def _mask(self, diameter):
        in_camera = self.r_cam.T @ (self.disc - self.t_cam)
        u = K[0, 0] * in_camera[0] / in_camera[2] + K[0, 2]
        v = K[1, 1] * in_camera[1] / in_camera[2] + K[1, 2]
        rows, cols = np.mgrid[0:480, 0:640]
        radius = K[0, 0] * diameter / 2 / in_camera[2]
        return (cols - u) ** 2 + (rows - v) ** 2 <= radius**2

    def _hit(self, centroid):
        ray = self.r_cam @ np.array(disc_align.camera_ray(centroid, K, np.zeros(5)))
        return disc_align.plane_intersection(self.t_cam, ray, self.disc[0])

    def test_the_front_camera_mount_is_the_as_built_calibration(self):
        import cv2

        storage = cv2.FileStorage(MIRA, cv2.FILE_STORAGE_READ)
        mira = storage.getNode("base_link_T_camera_link").mat()
        storage.release()
        origin, rpy = camera_mount("front")
        np.testing.assert_allclose(mira[:3, 3], origin, atol=1e-6)
        np.testing.assert_allclose(mira[:3, :3], rotation(*np.radians(rpy)), atol=1e-6)

    def test_the_simulated_blade_carries_the_surveyed_disc(self):
        nearest = min(np.linalg.norm(face - self.disc) for face in world_disc_faces())
        self.assertLess(nearest, 0.002)

    def test_mask_seen_after_the_sidestep_recovers_the_disc(self):
        point = self._hit(disc_align.mask_centroid(self._mask(0.080)))
        self.assertLess(float(np.linalg.norm(np.array(point) - self.disc)), 0.005)

    def test_size_check_catches_a_circle_that_is_not_a_disc(self):
        for diameter, agrees in ((0.080, True), (0.020, False)):
            centroid = disc_align.mask_centroid(self._mask(diameter))
            size_range = disc_align.range_from_diameter(centroid[2], K[0, 0], 0.080)
            gap = abs(math.dist(self._hit(centroid), tuple(self.t_cam)) - size_range)
            self.assertEqual(gap < 0.25, agrees, msg=f"size gap {gap:.3f} m")

    def test_ray_pointing_away_from_the_plane_is_rejected(self):
        self.assertIsNone(
            disc_align.plane_intersection(self.t_cam, (-1.0, 0.0, 0.0), self.disc[0])
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
