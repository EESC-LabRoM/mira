#!/usr/bin/env python3
"""*** Regression: the drone dashed back to the takeoff pad. ***

Mission 1 flies the circuit on traj_gen's setpoints, so px4_flight_manager sits
in HOLDING publishing nothing while the drone crosses the arena. Its own target
is still the takeoff hold point. Mission 3's first goal then walked from that
stale target, which put the setpoint metres behind the drone and flew it there
at whatever the airframe could do.
"""
import math
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../scripts"))

from geometry_msgs.msg import PoseStamped  # noqa: E402
from px4_flight_manager import CRUISING, HOLDING, PX4FlightManager  # noqa: E402

TAKEOFF_NED = (-6.0, -2.25, -1.5)
CIRCUIT_END = (1.2, -0.35, -1.2)


def manager(state=HOLDING, heading=0.2, goal_yaw=False, local_flu=False):
    return SimpleNamespace(
        state=state,
        target=TAKEOFF_NED,
        goal=TAKEOFF_NED,
        target_yaw=1.57,
        local_flu=local_flu,
        goal_yaw=goal_yaw,
        cruise_speed=0.5,
        peak_alt=2.0,
        min_local_alt=1.0,
        arrive_tolerance=0.2,
        settle_speed=0.2,
        arrive_yaw_tolerance=0.1,
        position=SimpleNamespace(
            x=CIRCUIT_END[0],
            y=CIRCUIT_END[1],
            z=CIRCUIT_END[2],
            heading=heading,
            vx=0.0,
            vy=0.0,
            vz=0.0,
        ),
        statuses=[],
        publish_status=lambda status: None,
        get_logger=lambda: SimpleNamespace(info=lambda message: None),
        _rate=lambda: 50.0,
    )


def goal_msg(x, y, z, yaw=None):
    msg = PoseStamped()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
    if yaw is not None:
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
    return msg


class TestGoalWalksFromTheVehicle(unittest.TestCase):
    def test_the_walk_starts_at_the_drone_not_the_last_target(self):
        node = manager()
        PX4FlightManager.on_goal(node, goal_msg(0.0, 2.7, 3.0))
        self.assertEqual(node.state, CRUISING)
        self.assertEqual(node.target, CIRCUIT_END)

    def test_the_first_step_is_one_cruise_step_long(self):
        node = manager()
        PX4FlightManager.on_goal(node, goal_msg(0.0, 2.7, 3.0))
        step = PX4FlightManager.step_toward(node, node.goal)
        travelled = math.dist(step, CIRCUIT_END)
        self.assertAlmostEqual(travelled, node.cruise_speed / 50.0, places=6)

    def test_the_heading_comes_from_the_vehicle_too(self):
        node = manager(heading=0.2)
        PX4FlightManager.on_goal(node, goal_msg(0.0, 2.7, 3.0))
        self.assertAlmostEqual(node.target_yaw, 0.2)

    def test_an_unknown_heading_keeps_the_last_one(self):
        node = manager(heading=float("nan"))
        PX4FlightManager.on_goal(node, goal_msg(0.0, 2.7, 3.0))
        self.assertAlmostEqual(node.target_yaw, 1.57)

    def test_an_enu_goal_yaw_is_converted_to_ned(self):
        node = manager(goal_yaw=True)
        PX4FlightManager.on_goal(node, goal_msg(0.0, 2.7, 3.0, math.pi / 2.0))
        self.assertAlmostEqual(node.target_yaw, 0.0)

    def test_a_local_flu_goal_yaw_is_converted_to_ned(self):
        node = manager(goal_yaw=True, local_flu=True)
        PX4FlightManager.on_goal(node, goal_msg(0.0, 2.7, 3.0, math.pi / 2.0))
        self.assertAlmostEqual(node.target_yaw, -math.pi / 2.0)

    def test_a_yaw_goal_waits_for_alignment(self):
        node = manager(goal_yaw=True, heading=0.2)
        node.goal = CIRCUIT_END
        node.target_yaw = math.pi / 2.0
        self.assertFalse(PX4FlightManager.holding.fget(node))
        node.position.heading = math.pi / 2.0
        self.assertTrue(PX4FlightManager.holding.fget(node))

    def test_a_goal_before_takeoff_is_refused(self):
        node = manager(state="idle")
        PX4FlightManager.on_goal(node, goal_msg(0.0, 2.7, 3.0))
        self.assertEqual(node.state, "idle")
        self.assertEqual(node.target, TAKEOFF_NED)


if __name__ == "__main__":
    unittest.main(verbosity=2)
