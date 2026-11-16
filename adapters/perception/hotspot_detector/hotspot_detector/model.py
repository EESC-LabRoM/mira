import math

import cv2
import numpy as np

# Optical (x right, y down, z forward) expressed in body FLU (forward, left, up).
OPTICAL_TO_FLU = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])

TARGET = (0, 0, 255)
PROPOSAL = (255, 160, 0)


def rot_quat(w, x, y, z):
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def camera_mount(calibration_file):
    """Mount offset and rotation from a calibration_<sensor>_<airframe>.yaml."""
    storage = cv2.FileStorage(calibration_file, cv2.FILE_STORAGE_READ)
    base_t_camera = storage.getNode("base_link_T_camera_link").mat()
    storage.release()
    return base_t_camera[:3, 3], base_t_camera[:3, :3]


def camera_rotation(body_rot, base_t_camera):
    return body_rot @ base_t_camera @ OPTICAL_TO_FLU


def interpolate_pose(poses, stamp, max_age):
    if not poses:
        return None
    nearest = min(poses, key=lambda pose: abs(pose[0] - stamp))
    age = abs(nearest[0] - stamp)
    if age > max_age:
        return None
    before = max((pose for pose in poses if pose[0] <= stamp), key=lambda pose: pose[0], default=nearest)
    after = min((pose for pose in poses if pose[0] >= stamp), key=lambda pose: pose[0], default=nearest)
    if before[0] == after[0]:
        xyz, quat = before[1], before[2]
    else:
        alpha = (stamp - before[0]) / (after[0] - before[0])
        xyz = before[1] + alpha * (after[1] - before[1])
        end = after[2] if np.dot(before[2], after[2]) >= 0.0 else -after[2]
        quat = before[2] + alpha * (end - before[2])
        quat /= np.linalg.norm(quat)
    return xyz, rot_quat(quat[3], quat[0], quat[1], quat[2]), age


def project_to_plane(pixel, k, origin, rotation, plane_z):
    ray = rotation @ np.linalg.solve(k, np.array([pixel[0], pixel[1], 1.0]))
    if abs(ray[2]) < 1e-6:
        return None
    distance = (plane_z - origin[2]) / ray[2]
    return origin + distance * ray if distance > 0.0 else None


def decode(data, height, width, encoding):
    """Image message to contiguous BGR, without cv_bridge's numpy ABI coupling."""
    frame = np.frombuffer(data, np.uint8).reshape(height, width, -1)
    return np.ascontiguousarray(
        frame[:, :, 2::-1] if encoding.startswith("rgb") else frame[:, :, :3]
    )


def fov_matrix(shape, hfov_deg, vfov_deg):
    """Pinhole intrinsics for an array that only states its field of view."""
    height, width = shape
    return np.array([
        [width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0)), 0.0, width / 2.0],
        [0.0, height / (2.0 * math.tan(math.radians(vfov_deg) / 2.0)), height / 2.0],
        [0.0, 0.0, 1.0],
    ])


def project_to_pixel(point, k, origin, rotation):
    local = rotation.T @ (np.asarray(point, float) - origin)
    if local[2] <= 1e-6:
        return None
    return (k @ (local / local[2]))[:2]


def lid_pose(mask, k, lid_m):
    """Lid corners in pixels and its centre in the camera frame, or None.

    The mask's rotated rectangle carries the lid's four corners, so the pose
    comes from its known metric size and needs no floor plane.
    """
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = max(contours, key=cv2.contourArea, default=None)
    if best is None or len(best) < 4 or cv2.contourArea(best) < 16.0:
        return None
    image = cv2.boxPoints(cv2.minAreaRect(best)).astype(np.float32)
    long_m, short_m = max(lid_m), min(lid_m)
    first = np.linalg.norm(image[1] - image[0]) >= np.linalg.norm(image[2] - image[1])
    a, b = (long_m, short_m) if first else (short_m, long_m)
    obj = np.array(
        [[-a, -b], [a, -b], [a, b], [-a, b]], np.float32
    ) / 2.0
    obj = np.hstack([obj, np.zeros((4, 1), np.float32)])
    found, _, t = cv2.solvePnP(obj, image, k, None, flags=cv2.SOLVEPNP_IPPE)
    if not found or t[2][0] <= 0.0:
        return None
    return image, t.reshape(3)


def cells_covered(corners_world, k, origin, rotation, shape):
    """The lid drawn on the thermal grid, from its corners in the world frame.

    The crate is found in the down camera and read in the array, so the mask
    travels through the world rather than being resized between two images
    that do not share a field of view.
    """
    pixels = [project_to_pixel(corner, k, origin, rotation)
              for corner in corners_world]
    cells = np.zeros(shape, np.uint8)
    if any(pixel is None for pixel in pixels):
        return cells
    cv2.fillPoly(cells, [np.round(pixels).astype(np.int32)], 255)
    return cells


def score_in(field, cells, count=3):
    """Mean of the hottest cells the crate covers, above the frame's median [degC].

    Zero when the crate falls outside the array: the down camera sees wider
    than it does, so a latched crate is not always one that can be read.
    """
    inside = cells > 0
    if not inside.any():
        return 0.0
    values = np.sort(field[inside])[-max(1, int(count)):]
    return float(values.mean() - np.median(field))


def overlay(image_bgr, label="", lids=(), winner=None):
    """How each crate scored, for a person to look at."""
    grey = cv2.cvtColor(cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
    out = (grey * 0.45).astype(np.uint8)

    for index, (corners, score) in enumerate(lids):
        chosen = index == winner
        colour = TARGET if chosen else PROPOSAL
        centre = np.asarray(corners, float).mean(axis=0)
        anchor = (int(round(centre[0])), int(round(centre[1])))
        cv2.polylines(out, [np.asarray(corners).astype(np.int32)], True, colour,
                      2 if chosen else 1)
        cv2.drawMarker(out, anchor, colour, cv2.MARKER_CROSS, 24, 2 if chosen else 1)
        cv2.putText(out, f"{score:.2f}", (anchor[0] + 14, anchor[1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
    if not lids:
        cv2.putText(out, "no crates", (10, out.shape[0] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    if label:
        cv2.putText(out, label, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return out
