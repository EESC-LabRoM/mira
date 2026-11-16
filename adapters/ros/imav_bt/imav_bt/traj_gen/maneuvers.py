from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from imav_bt.traj_gen.path import CircuitPath
from imav_bt.traj_gen.segments import GateSegment, LinkSegment, _add, _norm, _scale, _sub

ZERO = (0.0, 0.0, 0.0)
WAYPOINT_IDS = ("goto_waypoint", "descend_waypoint")


def local_routes(routes, origin):
    """Route waypoints in the survey's frame, like load_gates does for gates."""
    for route in routes.values():
        for point in route["waypoints"]:
            point["position"] = [
                p - o for p, o in zip(point["position"], origin)
            ]
    return routes


@dataclass(frozen=True)
class Completion:
    position: float
    speed: float
    settle_timeout: float
    vertical: Optional[float] = None
    vertical_speed: Optional[float] = None

    def satisfied(self, position, velocity, target, target_velocity=ZERO):
        if self.vertical is None:
            return (
                _norm(_sub(tuple(position), tuple(target))) <= self.position
                and _norm(_sub(tuple(velocity), tuple(target_velocity)))
                <= self.speed
            )
        return (
            abs(position[2] - target[2]) <= self.vertical
            and math.hypot(position[0] - target[0], position[1] - target[1])
            <= self.position
            and abs(velocity[2] - target_velocity[2]) <= self.vertical_speed
        )


class VerticalSegment:
    def __init__(self, start, target_z, v_max, a_max):
        self.start = tuple(start)
        self.target_z = float(target_z)
        height = self.target_z - self.start[2]
        self.sign = 1.0 if height >= 0.0 else -1.0
        travel = abs(height)
        self.end = (self.start[0], self.start[1], self.target_z)

        if travel < 1e-9:
            self.t_ramp = self.t_flat = self.duration = 0.0
            self.peak = 0.0
            self.a_max = float(a_max)
            return

        self.a_max = float(a_max)
        ramp = float(v_max) / self.a_max
        ramp_travel = 0.5 * self.a_max * ramp * ramp
        if travel >= 2.0 * ramp_travel:
            self.peak = float(v_max)
            self.t_ramp = ramp
            self.t_flat = (travel - 2.0 * ramp_travel) / self.peak
        else:
            self.peak = math.sqrt(self.a_max * travel)
            self.t_ramp = self.peak / self.a_max
            self.t_flat = 0.0
        self.duration = 2.0 * self.t_ramp + self.t_flat

    def evaluate(self, t):
        t = min(max(float(t), 0.0), self.duration)
        if self.duration == 0.0:
            return self.end, ZERO
        if t < self.t_ramp:
            travelled = 0.5 * self.a_max * t * t
            speed = self.a_max * t
        elif t < self.t_ramp + self.t_flat:
            travelled = (
                0.5 * self.peak * self.t_ramp + self.peak * (t - self.t_ramp)
            )
            speed = self.peak
        else:
            remaining = self.duration - t
            travelled = (
                abs(self.target_z - self.start[2])
                - 0.5 * self.a_max * remaining * remaining
            )
            speed = self.a_max * remaining
        z = self.start[2] + self.sign * travelled
        return (self.start[0], self.start[1], z), (0.0, 0.0, self.sign * speed)


class CompositeSegment:
    def __init__(self, parts):
        self.parts = list(parts)
        self.start = self.parts[0].evaluate(0.0)[0]
        self.end = self.parts[-1].evaluate(self.parts[-1].duration)[0]
        self.duration = sum(part.duration for part in self.parts)

    def evaluate(self, t):
        t = min(max(t, 0.0), self.duration)
        elapsed = 0.0
        for part in self.parts:
            if t < elapsed + part.duration:
                return part.evaluate(t - elapsed)
            elapsed += part.duration
        last = self.parts[-1]
        return last.evaluate(last.duration)


class ManeuverLibrary:
    def __init__(
        self,
        gates,
        v_max=1.5,
        a_max=2.0,
        v_descent=0.6,
        a_descent=1.0,
        stage_distance=1.0,
        routes=None,
        transitions=None,
        finish=None,
    ):
        self.gates = {gate.element_id: gate for gate in gates}
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.v_descent = float(v_descent)
        self.a_descent = float(a_descent)
        self.stage_distance = float(stage_distance)
        self.transitions = transitions or {}
        self.routes = routes or {}
        self.finish = tuple(finish) if finish is not None else None
        self.offsets = {element_id: ZERO for element_id in self.gates}
        self.waypoint = None
        self.path = None
        self.lead_duration = 0.0

    @property
    def maneuver_ids(self):
        ids = []
        for element_id in self.gates:
            ids.extend(
                (
                    f"stage_{element_id}",
                    f"approach_{element_id}",
                    f"traverse_{element_id}",
                    f"descend_{element_id}",
                )
            )
        ids.extend(WAYPOINT_IDS)
        ids.extend(self.routes)
        ids.append("deviate_tube_post")
        ids.append("circuit")
        return tuple(ids)

    def set_waypoint(self, point):
        self.waypoint = tuple(float(value) for value in point)

    def set_offset(self, element_id, offset):
        if element_id not in self.gates:
            return False
        self.offsets[element_id] = tuple(offset)
        return True

    def heading(self, maneuver_id):
        if maneuver_id in WAYPOINT_IDS:
            return None
        if maneuver_id in self.routes:
            x, y = self.routes[maneuver_id]["heading"]
            return math.atan2(y, x)
        element_id = (
            "tube_post"
            if maneuver_id == "deviate_tube_post"
            else maneuver_id.partition("_")[2]
        )
        gate = self.gates[element_id] if element_id else next(iter(self.gates.values()))
        return math.atan2(gate.direction[1], gate.direction[0])

    def heading_at(self, maneuver_id, elapsed):
        if maneuver_id != "circuit" or self.path is None:
            return None
        direction = self.path.direction_at(
            max(0.0, float(elapsed) - self.lead_duration)
        )
        return math.atan2(direction[1], direction[0])

    def target_at(self, maneuver_id, elapsed):
        if maneuver_id == "circuit" and self.path is not None:
            elapsed = max(0.0, float(elapsed) - self.lead_duration)
            if self.finish is not None and elapsed >= self.path.duration:
                return "finish"
            return self.path.element_at(elapsed)
        element_id = (
            "tube_post"
            if maneuver_id == "deviate_tube_post"
            else maneuver_id.partition("_")[2]
        )
        return element_id if element_id in self.gates else ""


    def circuit(self, position, velocity=ZERO):
        fastest = max(gate.v_gate for gate in self.gates.values())
        if fastest > self.v_max:
            raise ValueError(f"gate speed {fastest} exceeds v_max {self.v_max}")
        self.path = CircuitPath(
            list(self.gates.values()),
            v_max=self.v_max,
            a_max=self.a_max,
            transitions=self.transitions,
        )
        self.path.offsets.update(self.offsets)
        self.path._build()
        entry, entry_velocity = self.path.evaluate(0.0)
        lead = LinkSegment(
            tuple(position),
            tuple(velocity),
            entry,
            entry_velocity,
            self.v_max,
            self.a_max,
        )
        parts = [lead, self.path]
        if self.finish is not None:
            crossing = self.path.segments[-1]
            finish = _add(
                self.finish,
                self.offsets[next(reversed(self.gates))],
            )
            parts.append(
                LinkSegment(
                    crossing.end,
                    crossing.end_velocity,
                    finish,
                    ZERO,
                    self.v_max,
                    self.a_max,
                )
            )
        self.lead_duration = lead.duration
        return CompositeSegment(parts)

    def replan(self, element_id, offset, elapsed):
        if self.path is None or element_id not in self.gates:
            return False
        previous = self.path.offsets[element_id]
        if not self.path.replan(
            element_id, offset, max(0.0, elapsed - self.lead_duration)
        ):
            return False
        if self.path.degenerate:
            self.path.replan(element_id, previous, 0.0)
            return False
        self.offsets[element_id] = tuple(offset)
        return True

    def gate_segment(self, element_id):
        gate = self.gates[element_id]
        offset = self.offsets[element_id]
        return GateSegment(
            _add(gate.plane_point, offset),
            gate.direction,
            gate.v_gate,
            gate.half_length,
        )

    def stage_target(self, maneuver_id):
        crossing = self.gate_segment(maneuver_id[len("stage_") :])
        return _add(
            crossing.start, _scale(crossing.direction, -self.stage_distance)
        )

    def stage_horizontal(self, maneuver_id, position, velocity):
        target = self.stage_target(maneuver_id)
        return LinkSegment(
            tuple(position),
            tuple(velocity),
            (target[0], target[1], position[2]),
            ZERO,
            self.v_max,
            self.a_max,
        )

    def stage_descent(self, maneuver_id, position):
        return VerticalSegment(
            tuple(position),
            self.stage_target(maneuver_id)[2],
            self.v_descent,
            self.a_descent,
        )

    def build(self, maneuver_id, position, velocity=ZERO):
        if maneuver_id in self.routes:
            route = self.routes[maneuver_id]
            v_max = float(route["v_max"])
            a_max = float(route["a_max"])
            parts = []
            start, start_velocity = tuple(position), tuple(velocity)
            for point in route["waypoints"]:
                end = tuple(point["position"])
                end_velocity = tuple(point["velocity"])
                parts.append(
                    LinkSegment(
                        start,
                        start_velocity,
                        end,
                        end_velocity,
                        float(point.get("v_max", v_max)),
                        float(point.get("a_max", a_max)),
                    )
                )
                start, start_velocity = end, end_velocity
            return CompositeSegment(parts)

        if maneuver_id == "circuit":
            return self.circuit(position, velocity)

        if maneuver_id == "deviate_tube_post":
            crossing = self.gate_segment("tube_post")
            connector = LinkSegment(
                tuple(position),
                tuple(velocity),
                crossing.start,
                crossing.start_velocity,
                self.v_max,
                self.a_max,
            )
            return CompositeSegment([connector, crossing])

        if maneuver_id == "goto_waypoint":
            return LinkSegment(
                tuple(position),
                tuple(velocity),
                self.waypoint,
                ZERO,
                self.v_max,
                self.a_max,
            )

        if maneuver_id == "descend_waypoint":
            return VerticalSegment(
                tuple(position),
                self.waypoint[2],
                self.v_descent,
                self.a_descent,
            )

        kind, separator, element_id = maneuver_id.partition("_")
        if not separator or element_id not in self.gates:
            raise KeyError(maneuver_id)
        crossing = self.gate_segment(element_id)
        if kind == "stage":
            return self.stage_horizontal(maneuver_id, position, velocity)
        if kind == "approach":
            return LinkSegment(
                tuple(position),
                tuple(velocity),
                crossing.start,
                crossing.start_velocity,
                self.v_max,
                self.a_max,
            )
        if kind == "traverse":
            return crossing
        if kind == "descend":
            return VerticalSegment(
                tuple(position),
                crossing.start[2],
                self.v_descent,
                self.a_descent,
            )
        raise KeyError(maneuver_id)

    def completion(self, maneuver_id, default):
        if not maneuver_id.startswith("descend_"):
            return default
        return Completion(
            position=default.position,
            speed=default.speed,
            settle_timeout=max(default.settle_timeout, 6.0),
            vertical=0.03,
            vertical_speed=0.2,
        )

    def ready(
        self, maneuver_id, position, velocity, position_tolerance, speed_tolerance
    ):
        if maneuver_id in WAYPOINT_IDS:
            return self.waypoint is not None
        if maneuver_id.startswith("descend_"):
            element_id = maneuver_id[len("descend_") :]
            if element_id not in self.gates:
                return False
            entry = self.gate_segment(element_id).start
            horizontal = math.hypot(position[0] - entry[0], position[1] - entry[1])
            return (
                horizontal <= position_tolerance
                and _norm(tuple(velocity)) <= speed_tolerance
            )
        if (
            maneuver_id.startswith("approach_")
            or maneuver_id.startswith("stage_")
            or maneuver_id == "deviate_tube_post"
            or maneuver_id in self.routes
            or maneuver_id == "circuit"
        ):
            return True
        try:
            crossing = self.build(maneuver_id, position, velocity)
        except (KeyError, ValueError):
            return False
        expected = crossing.evaluate(0.0)[1]
        return (
            _norm(_sub(tuple(position), crossing.start)) <= position_tolerance
            and _norm(_sub(tuple(velocity), expected)) <= speed_tolerance
        )


def distance(a, b):
    return _norm(_sub(a, b))


def yaw_of(velocity, fallback=0.0):
    if velocity[0] or velocity[1]:
        return math.atan2(velocity[1], velocity[0])
    return fallback
