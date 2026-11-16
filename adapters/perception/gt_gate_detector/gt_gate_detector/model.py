from __future__ import annotations

import math
import random


class Gate:
    def __init__(self, element_id, position):
        self.element_id = element_id
        self.position = tuple(position)


class Config:
    def __init__(
        self,
        sigma_xyz=(0.02, 0.02, 0.03),
        latency_s=0.035,
        dropout_rate=0.0,
        outlier_rate=0.0,
        outlier_sigma=0.4,
        min_range=1.0,
        max_range=4.0,
        fov_down_deg=-52.0,
        fov_up_deg=7.0,
        fov_azimuth_deg=45.0,
        seed=0,
    ):
        self.sigma_xyz = tuple(sigma_xyz)
        self.latency_s = latency_s
        self.dropout_rate = dropout_rate
        self.outlier_rate = outlier_rate
        self.outlier_sigma = outlier_sigma
        self.min_range = min_range
        self.max_range = max_range
        self.fov_down = math.radians(fov_down_deg)
        self.fov_up = math.radians(fov_up_deg)
        self.fov_azimuth = math.radians(fov_azimuth_deg)
        self.seed = seed


def to_body(drone_xyz, drone_yaw, target_xyz):
    dx = target_xyz[0] - drone_xyz[0]
    dy = target_xyz[1] - drone_xyz[1]
    dz = target_xyz[2] - drone_xyz[2]
    c, s = math.cos(drone_yaw), math.sin(drone_yaw)
    return (dx * c + dy * s, -dx * s + dy * c, dz)


def geometry(drone_xyz, drone_yaw, target_xyz):
    body = to_body(drone_xyz, drone_yaw, target_xyz)
    ground = math.hypot(body[0], body[1])
    return (
        math.sqrt(ground * ground + body[2] * body[2]),
        math.atan2(body[2], ground),
        math.atan2(body[1], body[0]),
    )


def in_lidar_band(drone_xyz, drone_yaw, target_xyz, cfg):
    rng, elev, azim = geometry(drone_xyz, drone_yaw, target_xyz)
    if rng < cfg.min_range:
        return False, rng, elev, "closer than min range"
    if rng > cfg.max_range:
        return False, rng, elev, "beyond max range"
    if abs(azim) > cfg.fov_azimuth:
        return False, rng, elev, "outside the frontal sector"
    if elev > cfg.fov_up:
        return False, rng, elev, "above the upper limit"
    if elev < cfg.fov_down:
        return False, rng, elev, "below the lower limit"
    return True, rng, elev, ""


def confirmation_limit(height_above_drone, cfg):
    if height_above_drone <= 0 or cfg.fov_up <= 0:
        return None
    return height_above_drone / math.tan(cfg.fov_up)


class Detector:
    def __init__(self, gates, cfg):
        self.gates = list(gates)
        self.cfg = cfg
        self.rng = random.Random(cfg.seed)
        self.dropped = 0
        self.outliers = 0

    def vision(self, drone_xyz, drone_yaw):
        out = []
        for gate in self.gates:
            rng, elev, azim = geometry(drone_xyz, drone_yaw, gate.position)
            if not (self.cfg.min_range <= rng <= self.cfg.max_range):
                continue
            if abs(azim) > self.cfg.fov_azimuth:
                continue
            if self.rng.random() < self.cfg.dropout_rate:
                self.dropped += 1
                continue
            body = to_body(drone_xyz, drone_yaw, gate.position)
            sigma = self.cfg.sigma_xyz
            noisy = [
                body[k] + self.rng.gauss(0.0, sigma[k]) for k in range(3)
            ]
            if self.rng.random() < self.cfg.outlier_rate:
                self.outliers += 1
                noisy = [
                    v + self.rng.gauss(0.0, self.cfg.outlier_sigma)
                    for v in noisy
                ]
            span = self.cfg.max_range - self.cfg.min_range
            conf = 1.0 - 0.4 * (
                (rng - self.cfg.min_range) / span if span > 0 else 0.0
            )
            out.append((gate.element_id, tuple(noisy), sigma, conf))
        return out

    def lidar(self, drone_xyz, drone_yaw):
        out = []
        for gate in self.gates:
            ok, rng, elev, _ = in_lidar_band(
                drone_xyz, drone_yaw, gate.position, self.cfg
            )
            if ok:
                out.append(
                    (
                        gate.element_id,
                        to_body(drone_xyz, drone_yaw, gate.position),
                        rng,
                        elev,
                    )
                )
        return out
