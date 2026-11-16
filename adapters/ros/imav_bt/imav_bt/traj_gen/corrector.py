import math


class PoseBuffer:
    def __init__(self, window_s=2.0):
        self.window_s = window_s
        self._poses = []

    def push(self, t, xyz, yaw):
        self._poses.append((t, tuple(xyz), yaw))
        cutoff = t - self.window_s
        while len(self._poses) > 2 and self._poses[0][0] < cutoff:
            self._poses.pop(0)

    def at(self, t):
        if not self._poses or t < self._poses[0][0] or t > self._poses[-1][0]:
            return None
        for (t0, p0, y0), (t1, p1, y1) in zip(self._poses, self._poses[1:]):
            if t0 <= t <= t1:
                k = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                xyz = tuple(p0[i] + k * (p1[i] - p0[i]) for i in range(3))
                return xyz, y0 + k * _wrap(y1 - y0)
        return self._poses[-1][1], self._poses[-1][2]


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def to_map(drone_xyz, drone_yaw, body_xyz):
    f, l, u = body_xyz
    c, s = math.cos(drone_yaw), math.sin(drone_yaw)
    return (
        drone_xyz[0] + f * c - l * s,
        drone_xyz[1] + f * s + l * c,
        drone_xyz[2] + u,
    )


class Correction:
    def __init__(self):
        self.reseed()
        self.outliers = 0

    def reseed(self):
        self.offset = (0.0, 0.0, 0.0)
        self.accepted = 0
        self.last_update = 0.0
        self.frozen = False
        self.consecutive_outliers = 0


class Corrector:
    def __init__(
        self,
        gates,
        outlier_gate=0.30,
        clamp=0.30,
        tau=1.0,
        stale_after=0.5,
        window_s=2.0,
        reseed_after=10,
    ):
        self.gates = dict(gates)
        self.outlier_gate = outlier_gate
        self.clamp = clamp
        self.tau = tau
        self.stale_after = stale_after
        self.reseed_after = reseed_after
        self.poses = PoseBuffer(window_s)
        self.state = {k: Correction() for k in self.gates}

    def push_pose(self, t, xyz, yaw):
        self.poses.push(t, xyz, yaw)

    def update(self, element_id, t_capture, body_xyz):
        if element_id not in self.state:
            return "unknown_element"
        pose = self.poses.at(t_capture)
        if pose is None:
            return "stale_pose"

        st = self.state[element_id]
        if st.accepted and t_capture <= st.last_update:
            st.outliers += 1
            return "out_of_order"

        measured = to_map(pose[0], pose[1], body_xyz)
        surveyed = self.gates[element_id]
        raw = tuple(measured[i] - surveyed[i] for i in range(3))

        if st.accepted:
            if _norm(raw, st.offset) > self.outlier_gate:
                st.outliers += 1
                st.consecutive_outliers += 1
                if st.consecutive_outliers >= self.reseed_after:
                    st.reseed()
                return "outlier"
        elif _norm(raw, (0.0, 0.0, 0.0)) > self.clamp:
            st.outliers += 1
            return "implausible_seed"

        k = (
            1.0
            if not st.accepted
            else 1.0 - math.exp(-(t_capture - st.last_update) / self.tau)
        )
        blended = tuple(
            st.offset[i] + k * (raw[i] - st.offset[i]) for i in range(3)
        )
        st.offset = tuple(_clamp(v, self.clamp) for v in blended)
        st.accepted += 1
        st.last_update = t_capture
        st.frozen = False
        st.consecutive_outliers = 0
        return None

    def tick(self, now):
        for st in self.state.values():
            if st.accepted and now - st.last_update > self.stale_after:
                st.frozen = True

    def offset_of(self, element_id):
        return self.state[element_id].offset


def _norm(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def _clamp(v, limit):
    return max(-limit, min(limit, v))
