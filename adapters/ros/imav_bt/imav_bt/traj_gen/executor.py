from __future__ import annotations

import math
from dataclasses import dataclass

from imav_bt.traj_gen.maneuvers import ZERO, Completion
from imav_bt.traj_gen.segments import sample_positions


def slew(current, target, limit):
    delta = (target - current + math.pi) % (2.0 * math.pi) - math.pi
    return current + max(-limit, min(limit, delta))


@dataclass(frozen=True)
class Command:
    position: tuple
    velocity: tuple
    yaw: float
    phase: str
    progress: float


@dataclass(frozen=True)
class Event:
    status: str
    detail: str


class ManeuverExecutor:
    def __init__(
        self,
        library,
        goal_tolerance=0.08,
        speed_tolerance=0.2,
        entry_tolerance=0.12,
        stable_samples=3,
        settle_timeout=3.0,
        yaw_rate=0.6,
        yaw_tolerance=0.05,
    ):
        self.library = library
        self.goal_tolerance = float(goal_tolerance)
        self.speed_tolerance = float(speed_tolerance)
        self.entry_tolerance = float(entry_tolerance)
        self.stable_samples = int(stable_samples)
        self.settle_timeout = float(settle_timeout)
        self.default_completion = Completion(
            position=self.goal_tolerance,
            speed=self.speed_tolerance,
            settle_timeout=self.settle_timeout,
        )
        self.completion = self.default_completion
        self.position = ZERO
        self.velocity = ZERO
        self.yaw = 0.0
        self.odom_valid = False
        self.active_id = None
        self.segment = None
        self.started_at = 0.0
        self.stable_count = 0
        self.yaw_rate = float(yaw_rate)
        self.yaw_tolerance = float(yaw_tolerance)
        self.yaw_command = None
        self.desired_yaw = 0.0
        self.align_position = None
        self.sampled_at = None
        self.stage_phase = None

    def update_odometry(self, position, velocity, yaw):
        self.position = tuple(position)
        self.velocity = tuple(velocity)
        self.yaw = float(yaw)
        self.odom_valid = True

    def can_start(self, maneuver_id):
        if not self.odom_valid:
            return False, "no odometry"
        if self.active_id is not None:
            return False, f"{self.active_id} is already running"
        if maneuver_id not in self.library.maneuver_ids:
            return False, f"unknown maneuver {maneuver_id}"
        if not self.library.ready(
            maneuver_id,
            self.position,
            self.velocity,
            self.entry_tolerance,
            self.speed_tolerance,
        ):
            return False, "not settled at the maneuver entry, or no waypoint set"
        return True, ""

    def start(self, maneuver_id, now):
        ok, reason = self.can_start(maneuver_id)
        if not ok:
            return False, reason
        self.stage_phase = "translating" if maneuver_id.startswith("stage_") else None
        self.segment = (
            self.library.stage_horizontal(maneuver_id, self.position, self.velocity)
            if self.stage_phase
            else None
        )
        self.align_position = self.position
        heading = self.library.heading(maneuver_id)
        self.desired_yaw = self.yaw if heading is None else heading
        self.yaw_command = self.yaw
        self.sampled_at = float(now)
        self.completion = self.library.completion(
            maneuver_id, self.default_completion
        )
        self.active_id = maneuver_id
        self.started_at = float(now)
        self.stable_count = 0
        return True, ""

    def replan(self, element_id, offset, now):
        if self.active_id is None:
            return self.library.set_offset(element_id, offset)
        if self.segment is None:
            return False
        return self.library.replan(
            element_id, offset, max(0.0, float(now) - self.started_at)
        )
    def remaining_path(self, now):
        if self.segment is None:
            return []
        elapsed = max(0.0, float(now) - self.started_at)
        return sample_positions(self.segment, elapsed)

    def target_at(self, now):
        if self.active_id is None:
            return ""
        return self.library.target_at(
            self.active_id, max(0.0, float(now) - self.started_at)
        )


    def cancel(self):
        if self.active_id is None:
            return Event("canceled", "no active maneuver")
        maneuver_id = self.active_id
        self.active_id = None
        self.segment = None
        self.stage_phase = None
        return Event("canceled", f"{maneuver_id} canceled")

    def yaw_toward(self, now):
        if self.yaw_command is None:
            self.yaw_command = self.yaw
        previous = now if self.sampled_at is None else self.sampled_at
        limit = self.yaw_rate * max(0.0, float(now) - float(previous))
        self.sampled_at = float(now)
        self.yaw_command = slew(self.yaw_command, self.desired_yaw, limit)
        return self.yaw_command

    def aligned(self):
        error = (self.desired_yaw - self.yaw + math.pi) % (2.0 * math.pi) - math.pi
        return abs(error) <= self.yaw_tolerance

    def face_along(self, elapsed):
        heading = self.library.heading_at(self.active_id, elapsed)
        if heading is not None:
            self.desired_yaw = heading

    def sample(self, now):
        if self.active_id is None:
            return None, None

        if self.segment is not None:
            self.face_along(max(0.0, float(now) - self.started_at))
        yaw = self.yaw_toward(now)
        if self.segment is None:
            if not self.aligned():
                if float(now) - self.started_at > math.pi / self.yaw_rate + self.settle_timeout:
                    maneuver_id = self.active_id
                    self.active_id = None
                    self.stage_phase = None
                    return (
                        Command(self.align_position, ZERO, yaw, "hold", 0.0),
                        Event("failed", f"{maneuver_id} did not reach its heading"),
                    )
                return (
                    Command(self.align_position, ZERO, yaw, "aligning", 0.0),
                    None,
                )
            self.segment = (
                self.library.stage_descent(self.active_id, self.position)
                if self.stage_phase == "aligning"
                else self.library.build(self.active_id, self.position, self.velocity)
            )
            if self.stage_phase == "aligning":
                element_id = self.active_id[len("stage_") :]
                self.completion = self.library.completion(
                    f"descend_{element_id}", self.default_completion
                )
                self.stage_phase = "descending"
            self.started_at = float(now)

        elapsed = max(0.0, float(now) - self.started_at)
        if elapsed < self.segment.duration:
            position, velocity = self.segment.evaluate(elapsed)
            return (
                Command(
                    position,
                    velocity,
                    yaw,
                    self.stage_phase or "tracking",
                    elapsed / self.segment.duration,
                ),
                None,
            )

        target, target_velocity = self.segment.evaluate(self.segment.duration)
        command = Command(
            target,
            target_velocity,
            yaw,
            "settling",
            1.0,
        )
        settled = self.completion.satisfied(
            self.position, self.velocity, target, target_velocity
        )
        self.stable_count = self.stable_count + 1 if settled else 0
        if self.stable_count >= self.stable_samples:
            if self.stage_phase == "translating":
                self.stage_phase = "aligning"
                self.segment = None
                self.align_position = self.position
                self.desired_yaw = self.library.heading(self.active_id)
                self.started_at = float(now)
                self.stable_count = 0
                return Command(self.position, ZERO, yaw, "aligning", 0.0), None
            maneuver_id = self.active_id
            self.active_id = None
            self.stage_phase = None
            self.segment = None
            return command, Event("succeeded", f"{maneuver_id} complete")
        if elapsed > self.segment.duration + self.completion.settle_timeout:
            maneuver_id = self.active_id
            self.active_id = None
            self.stage_phase = None
            self.segment = None
            hold = Command(self.position, ZERO, self.yaw_command, "hold", 1.0)
            return hold, Event("failed", f"{maneuver_id} did not settle")
        return command, None
