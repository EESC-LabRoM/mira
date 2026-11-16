from __future__ import annotations

from imav_bt.traj_gen.segments import GateSegment, LinkSegment, _sub


class Gate:
    def __init__(self, element_id, plane_point, direction, v_gate, half_length=0.5):
        self.element_id = element_id
        self.plane_point = plane_point
        self.direction = direction
        self.v_gate = v_gate
        self.half_length = half_length


class LinkTransition:
    def __init__(self, start, start_velocity, end, end_velocity, config, v_max, a_max):
        point = config["point"]
        velocity = config["velocity"]
        limit_v = config.get("v_max", v_max)
        limit_a = config.get("a_max", a_max)
        self.parts = (
            LinkSegment(start, start_velocity, point, velocity, limit_v, limit_a),
            LinkSegment(point, velocity, end, end_velocity, limit_v, limit_a),
        )
        self.start = start
        self.start_velocity = start_velocity
        self.end = end
        self.end_velocity = end_velocity
        self.duration = sum(part.duration for part in self.parts)

    def evaluate(self, t):
        if t < self.parts[0].duration:
            return self.parts[0].evaluate(t)
        return self.parts[1].evaluate(t - self.parts[0].duration)



class CircuitPath:
    def __init__(self, gates, v_max=2.5, a_max=3.0, transitions=None):
        self.gates = list(gates)
        self.v_max = v_max
        self.a_max = a_max
        self.transitions = transitions or {}
        self.offsets = {g.element_id: (0.0, 0.0, 0.0) for g in gates}
        self._build()

    def _build(self):
        self.segments = []
        self.gate_index = {}
        previous_gate = None
        for gate in self.gates:
            off = self.offsets[gate.element_id]
            plane = (
                gate.plane_point[0] + off[0],
                gate.plane_point[1] + off[1],
                gate.plane_point[2] + off[2],
            )
            seg = GateSegment(plane, gate.direction, gate.v_gate, gate.half_length)
            if self.segments:
                prev = self.segments[-1]
                config = self.transitions.get((previous_gate.element_id, gate.element_id))
                link = (
                    LinkTransition(
                        prev.end,
                        prev.end_velocity,
                        seg.start,
                        seg.start_velocity,
                        config,
                        self.v_max,
                        self.a_max,
                    )
                    if config
                    else LinkSegment(
                        prev.end,
                        prev.end_velocity,
                        seg.start,
                        seg.start_velocity,
                        self.v_max,
                        self.a_max,
                    )
                )
                self.segments.append(link)
            self.gate_index[gate.element_id] = len(self.segments)
            self.segments.append(seg)
            previous_gate = gate

        self.starts = []
        t = 0.0
        for seg in self.segments:
            self.starts.append(t)
            t += seg.duration
        self.duration = t
        self.degenerate = self._degenerate()

    def _degenerate(self):
        out = []
        for i, seg in enumerate(self.segments):
            if isinstance(seg, GateSegment) or i == 0:
                continue
            before, after = self.segments[i - 1], self.segments[i + 1]
            along = sum(
                a * b
                for a, b in zip(_sub(after.start, before.end), before.direction)
            )
            if along < 1e-6:
                out.append(
                    (
                        self.gates[i // 2].element_id,
                        self.gates[i // 2 + 1].element_id,
                        along,
                    )
                )
        return out

    def evaluate(self, t):
        i = self._index_at(t)
        return self.segments[i].evaluate(t - self.starts[i])

    def _index_at(self, t):
        i = 0
        while i + 1 < len(self.segments) and t >= self.starts[i + 1]:
            i += 1
        return i

    def phase_at(self, t):
        i = self._index_at(t)
        return (
            self.gates[(i + 1) // 2].element_id,
            "crossing" if isinstance(self.segments[i], GateSegment) else "approaching",
        )
    def element_at(self, t):
        i = self._index_at(t)
        return self.gates[(i + 1) // 2].element_id

    def direction_at(self, t):
        i = self._index_at(t)
        return self.gates[(i + 1) // 2].direction

    def locked(self, element_id, t):
        i = self.gate_index[element_id]
        return t >= self.starts[max(i - 1, 0)]

    def replan(self, element_id, offset, t):
        if self.locked(element_id, t):
            return False
        offset = tuple(offset)
        if offset == self.offsets[element_id]:
            return True
        self.offsets[element_id] = offset
        self._build()
        return True
