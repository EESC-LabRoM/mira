from __future__ import annotations

import math


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def _norm(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _unit(a):
    n = _norm(a)
    return _scale(a, 1.0 / n) if n > 0.0 else (0.0, 0.0, 0.0)


def sample_positions(segment, elapsed, dt=0.15, max_points=60):
    remaining = segment.duration - elapsed
    if remaining <= 0.0:
        return []
    count = min(max_points, max(2, int(remaining / dt) + 1))
    step = remaining / (count - 1)
    return [segment.evaluate(elapsed + step * i)[0] for i in range(count)]


class GateSegment:
    def __init__(self, plane_point, direction, v_gate, half_length=0.5):
        self.direction = _unit(direction)
        self.v_gate = v_gate
        self.half_length = half_length
        self.duration = 2.0 * half_length / v_gate
        self.start = _add(plane_point, _scale(self.direction, -half_length))
        self.end = _add(plane_point, _scale(self.direction, half_length))

    def evaluate(self, t):
        s = self.v_gate * min(max(t, 0.0), self.duration)
        return _add(self.start, _scale(self.direction, s)), _scale(
            self.direction, self.v_gate
        )

    @property
    def start_velocity(self):
        return _scale(self.direction, self.v_gate)

    @property
    def end_velocity(self):
        return self.start_velocity


class LinkSegment:
    def __init__(self, p0, v0, p1, v1, v_max, a_max):
        self.p0, self.v0, self.p1, self.v1 = p0, v0, p1, v1
        self.start, self.end = tuple(p0), tuple(p1)
        self.start_velocity, self.end_velocity = tuple(v0), tuple(v1)
        self.duration = _solve_duration(p0, v0, p1, v1, v_max, a_max)
        self._c = [
            _quintic(p0[i], v0[i], p1[i], v1[i], self.duration)
            for i in range(3)
        ]

    def evaluate(self, t):
        t = min(max(t, 0.0), self.duration)
        p = tuple(_poly(c, t) for c in self._c)
        v = tuple(_dpoly(c, t) for c in self._c)
        return p, v

    def peak(self):
        return _peak(self._c, self.duration)


def _quintic(p0, v0, p1, v1, T):
    h = (p1 - p0 - v0 * T) / (T**3)
    d = (v1 - v0) / (T**2)
    return [
        p0,
        v0,
        0.0,
        10.0 * h - 4.0 * d,
        (7.0 * d - 15.0 * h) / T,
        (6.0 * h - 3.0 * d) / (T**2),
    ]


def _poly(c, t):
    return c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))))


def _dpoly(c, t):
    return c[1] + t * (
        2.0 * c[2] + t * (3.0 * c[3] + t * (4.0 * c[4] + t * 5.0 * c[5]))
    )


def _ddpoly(c, t):
    return 2.0 * c[2] + t * (6.0 * c[3] + t * (12.0 * c[4] + t * 20.0 * c[5]))


def _peak(coeffs, T, samples=64):
    v_max = a_max = 0.0
    for k in range(samples + 1):
        t = T * k / samples
        v_max = max(v_max, _norm(tuple(_dpoly(c, t) for c in coeffs)))
        a_max = max(a_max, _norm(tuple(_ddpoly(c, t) for c in coeffs)))
    return v_max, a_max


def _solve_duration(p0, v0, p1, v1, v_max, a_max, growth=1.1, cap=200):
    limit = max(v_max, _norm(v0), _norm(v1))
    chord = _norm(_sub(p1, p0))
    T = max(chord / limit, 1e-3)
    for _ in range(cap):
        c = [_quintic(p0[i], v0[i], p1[i], v1[i], T) for i in range(3)]
        pv, pa = _peak(c, T)
        if pv <= limit * 1.01 and pa <= a_max * 1.01:
            return T
        T *= growth
    return T
