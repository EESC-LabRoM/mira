#!/usr/bin/env python3

import math
import unittest

from imav_bt.traj_gen.executor import ManeuverExecutor
from imav_bt.traj_gen.maneuvers import ManeuverLibrary, ZERO
from imav_bt.traj_gen.path import Gate


def make_executor(**kwargs):
    gate = Gate("gate", (0.0, 1.0, 1.0), (0.0, 1.0, 0.0), 1.0, 0.3)
    return ManeuverExecutor(ManeuverLibrary([gate]), **kwargs)


FACING = math.pi / 2.0


class TestManeuverExecutor(unittest.TestCase):
    def test_requires_odometry(self):
        executor = make_executor()
        self.assertEqual(executor.can_start("approach_gate"),
                         (False, "no odometry"))

    def test_first_approach_command_matches_the_current_state(self):
        executor = make_executor()
        executor.update_odometry((0.2, -1.0, 1.1), (0.1, 0.0, 0.0), FACING)
        self.assertEqual(executor.start("approach_gate", 10.0), (True, ""))

        command, event = executor.sample(10.0)
        self.assertIsNone(event)
        self.assertEqual(command.position, (0.2, -1.0, 1.1))
        self.assertEqual(command.velocity, (0.1, 0.0, 0.0))

    def test_the_heading_is_reached_before_the_drone_translates(self):
        executor = make_executor(yaw_rate=1.0)
        executor.update_odometry((0.0, 0.0, 1.0), ZERO, 0.0)
        executor.start("approach_gate", 0.0)

        command, event = executor.sample(0.5)
        self.assertIsNone(event)
        self.assertEqual(command.phase, "aligning")
        self.assertEqual(command.position, (0.0, 0.0, 1.0))
        self.assertEqual(command.velocity, ZERO)
        self.assertAlmostEqual(command.yaw, 0.5, places=6)

        executor.update_odometry((0.0, 0.0, 1.0), ZERO, FACING)
        command, event = executor.sample(2.0)
        self.assertEqual(command.phase, "tracking")

    def test_stage_yaws_while_translating_and_waits_for_alignment_before_descent(self):
        executor = make_executor(yaw_rate=1.0)
        start = (0.0, -1.0, 1.5)
        executor.update_odometry(start, ZERO, 0.0)
        executor.start("stage_gate", 0.0)

        command, event = executor.sample(0.0)
        self.assertIsNone(event)
        self.assertEqual(command.phase, "translating")
        self.assertEqual(command.position, start)
        horizontal = executor.segment
        horizontal_end, _ = horizontal.evaluate(horizontal.duration)
        self.assertEqual(
            tuple(round(value, 9) for value in horizontal_end),
            (0.0, -0.3, 1.5),
        )
        middle, _ = executor.sample(horizontal.duration / 2.0)
        self.assertEqual(middle.position[2], start[2])
        self.assertGreater(middle.position[1], start[1])
        self.assertAlmostEqual(middle.yaw, min(horizontal.duration / 2.0, FACING))

        executor.update_odometry(horizontal_end, ZERO, 0.0)
        for index in range(3):
            command, event = executor.sample(horizontal.duration + 0.01 * index)
        self.assertIsNone(event)
        self.assertEqual(command.phase, "aligning")
        self.assertEqual(command.position, horizontal_end)

        command, _ = executor.sample(horizontal.duration + 0.5)
        self.assertEqual(command.position, horizontal_end)
        self.assertEqual(command.velocity, ZERO)

        executor.update_odometry(horizontal_end, ZERO, FACING)
        command, event = executor.sample(horizontal.duration + 2.0)
        self.assertIsNone(event)
        self.assertEqual(command.phase, "descending")
        descent = executor.segment
        for index in range(1, 10):
            command, _ = executor.sample(
                executor.started_at + descent.duration * index / 10.0
            )
            self.assertEqual(
                tuple(round(value, 9) for value in command.position[:2]),
                (0.0, -0.3),
            )
        target, _ = descent.evaluate(descent.duration)
        self.assertEqual(
            tuple(round(value, 9) for value in target),
            (0.0, -0.3, 1.0),
        )
        executor.update_odometry(target, ZERO, FACING)
        for index in range(4):
            command, event = executor.sample(
                executor.started_at + descent.duration + 0.01 * index
            )
        self.assertEqual(event.status, "succeeded")

    def test_the_commanded_heading_never_steps(self):
        executor = make_executor(yaw_rate=1.0)
        executor.update_odometry((0.0, 0.0, 1.0), ZERO, -math.pi)
        executor.start("approach_gate", 0.0)

        previous = -math.pi
        for index in range(1, 40):
            command, _ = executor.sample(0.05 * index)
            step = abs(
                (command.yaw - previous + math.pi) % (2.0 * math.pi) - math.pi
            )
            self.assertLessEqual(step, 1.0 * 0.05 + 1e-9)
            previous = command.yaw

    def test_cancel_stops_commanding(self):
        """Phase 3 owns the setpoint stream, so a cancelled maneuver must let
        go of it instead of holding its last point forever."""
        executor = make_executor()
        executor.update_odometry((0.0, 0.0, 1.0), ZERO, FACING)
        executor.start("approach_gate", 0.0)
        executor.update_odometry((0.1, 0.2, 1.1), (0.2, 0.0, 0.0), FACING)

        event = executor.cancel()
        command, _ = executor.sample(0.1)
        self.assertEqual(event.status, "canceled")
        self.assertIsNone(command)

    def test_success_requires_stable_odometry_samples(self):
        executor = make_executor(stable_samples=3)
        executor.update_odometry((0.0, 0.0, 1.0), ZERO, FACING)
        executor.start("approach_gate", 0.0)
        executor.sample(0.0)
        finish = executor.segment.duration
        # The approach ends AT v_gate, so arriving stopped is not arrival.
        target, target_velocity = executor.segment.evaluate(finish)
        executor.update_odometry(target, target_velocity, FACING)

        for index in range(2):
            _, event = executor.sample(finish + 0.01 * index)
            self.assertIsNone(event)
        command, event = executor.sample(finish + 0.02)
        self.assertEqual(event.status, "succeeded")
        self.assertEqual(command.position, target)

    def test_timeout_immediately_commands_current_position_hold(self):
        executor = make_executor(settle_timeout=0.5)
        executor.update_odometry((0.0, 0.0, 1.0), ZERO, FACING)
        executor.start("approach_gate", 0.0)
        executor.sample(0.0)
        finish = executor.segment.duration
        executor.update_odometry((1.0, -1.0, 1.5), (0.4, 0.0, 0.0), FACING)

        command, event = executor.sample(finish + 0.6)
        self.assertEqual(event.status, "failed")
        self.assertEqual(command.position, (1.0, -1.0, 1.5))
        self.assertEqual(command.velocity, ZERO)

    def test_traverse_rejects_a_position_jump(self):
        executor = make_executor()
        executor.update_odometry((0.0, 0.0, 1.0), ZERO, FACING)
        ok, reason = executor.can_start("traverse_gate")
        self.assertFalse(ok)
        self.assertIn("entry", reason)


class TestCompletionOwnership(unittest.TestCase):
    def test_success_stops_publishing_setpoints(self):
        executor = make_executor()
        crossing = executor.library.build("traverse_gate", ZERO)
        entry, v_gate = crossing.start, crossing.evaluate(0.0)[1]
        executor.update_odometry(entry, v_gate, FACING)
        self.assertEqual(executor.start("traverse_gate", 0.0), (True, ""))
        executor.sample(0.0)

        finish = crossing.duration
        _, exit_velocity = crossing.evaluate(finish)
        actual = (crossing.end[0], crossing.end[1] + 0.05, crossing.end[2])
        executor.update_odometry(actual, exit_velocity, FACING)
        for index in range(3):
            _, event = executor.sample(finish + 0.01 * index)
        self.assertEqual(event.status, "succeeded")

        command, _ = executor.sample(finish + 0.5)
        self.assertIsNone(command)


class TestDescendExecution(unittest.TestCase):
    """#35 end to end through the executor."""

    def setUp(self):
        blue = Gate("bars_blue", (0.0, -3.00, 0.20), (0.0, 1.0, 0.0), 1.0, 0.8)
        self.executor = ManeuverExecutor(
            ManeuverLibrary([blue], v_descent=0.6, a_descent=1.0))
        self.hover = (0.0, -3.80, 2.20)

    def _fly(self):
        self.executor.update_odometry(self.hover, ZERO, FACING)
        self.assertEqual(self.executor.start("descend_bars_blue", 0.0), (True, ""))
        self.executor.sample(0.0)
        return self.executor.segment.duration

    def test_a_forward_moving_drone_is_refused(self):
        self.executor.update_odometry(self.hover, (0.0, 1.0, 0.0), FACING)
        ok, reason = self.executor.can_start("descend_bars_blue")
        self.assertFalse(ok)
        self.assertEqual(
            reason, "not settled at the maneuver entry, or no waypoint set"
        )

    def test_the_commanded_path_holds_x_and_y(self):
        duration = self._fly()
        for i in range(1, 20):
            command, event = self.executor.sample(duration * i / 20.0)
            self.assertIsNone(event)
            self.assertAlmostEqual(command.position[0], self.hover[0], places=9)
            self.assertAlmostEqual(command.position[1], self.hover[1], places=9)

    def test_four_centimetres_of_altitude_error_is_not_success(self):
        duration = self._fly()
        self.executor.update_odometry((0.0, -3.80, 0.24), ZERO, 0.0)
        for i in range(6):
            _, event = self.executor.sample(duration + 0.1 * i)
            self.assertIsNone(event)

    def test_two_centimetres_and_horizontal_drift_is_success(self):
        # #35 asks for altitude and vertical rate. 5 cm of horizontal drift is
        # within the ordinary tolerance and must not fail the descent.
        duration = self._fly()
        self.executor.update_odometry((0.05, -3.80, 0.22), (0.0, 0.0, 0.05), 0.0)
        events = [self.executor.sample(duration + 0.1 * i)[1] for i in range(4)]
        self.assertIsNone(events[0])
        self.assertIsNone(events[1])
        self.assertEqual(events[2].status, "succeeded")

    def test_a_halted_descent_stops_commanding(self):
        duration = self._fly()
        self.executor.sample(duration * 0.5)
        self.executor.update_odometry((0.0, -3.80, 1.30), (0.0, 0.0, -0.6), 0.0)
        event = self.executor.cancel()
        command, _ = self.executor.sample(duration * 0.6)
        self.assertEqual(event.status, "canceled")
        self.assertIsNone(command)


if __name__ == "__main__":
    unittest.main(verbosity=2)
