"""Copper-disc geometry: a SAM3 mask bearing meets the surveyed disc plane x = const."""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

Vec3 = Tuple[float, float, float]


def mask_centroid(mask: np.ndarray) -> Optional[Tuple[float, float, float]]:
    """Centroid and area-equivalent diameter, in pixels."""
    rows, cols = np.nonzero(mask)
    if not len(rows):
        return None
    return float(cols.mean()), float(rows.mean()), 2.0 * math.sqrt(len(rows) / math.pi)


def camera_ray(
    centroid: Tuple[float, float, float],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> Vec3:
    """Unit direction through the centroid, in the camera optical frame."""
    import cv2

    normalized = cv2.undistortPoints(
        np.array([[[centroid[0], centroid[1]]]], dtype=np.float64),
        camera_matrix,
        distortion,
    ).reshape(2)
    ray = np.array([float(normalized[0]), float(normalized[1]), 1.0])
    return tuple(ray / float(np.linalg.norm(ray)))


def range_from_diameter(diameter_px: float, fx: float, disc_diameter_m: float) -> float:
    """Range a disc of known size would be at to span `diameter_px`."""
    return float(fx) * float(disc_diameter_m) / float(diameter_px)


def plane_intersection(
    origin: Sequence[float], direction: Sequence[float], plane_x: float
) -> Optional[Vec3]:
    """Where a ray meets the disc plane, or None if it runs away from it."""
    if abs(float(direction[0])) < 1e-6:
        return None
    t = (float(plane_x) - float(origin[0])) / float(direction[0])
    if t <= 0.0:
        return None
    return tuple(float(origin[i]) + t * float(direction[i]) for i in range(3))


def survey_error(point: Sequence[float], target: Sequence[float]) -> float:
    """Distance from a plane hit to the surveyed target disc."""
    return math.dist(tuple(point[:3]), tuple(target[:3]))


def candidates(
    detections,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    disc_diameter_m: float,
) -> List[Tuple[Vec3, float, float]]:
    """Per-mask (ray, size-implied range, score) in the camera optical frame."""
    out = []
    for detection in detections:
        centroid = mask_centroid(detection.mask)
        if centroid is None:
            continue
        out.append(
            (
                camera_ray(centroid, camera_matrix, distortion),
                range_from_diameter(
                    centroid[2], float(camera_matrix[0, 0]), disc_diameter_m
                ),
                float(detection.score),
            )
        )
    return out
