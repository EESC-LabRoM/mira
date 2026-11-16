#!/usr/bin/env python3
"""Phase 3 takes the setpoint stream off traj_gen before it flies."""
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../scripts"))

import px4_flight_manager  # noqa: E402
import traj_gen_node  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from imav_bt.traj_gen.executor import Command  # noqa: E402

ZERO = (0.0, 0.0, 0.0)
HERE = SimpleNamespace(x=1.0, y=2.0, z=-3.0, heading=0.5)


def traj_gen(stopped=False):
    published = []
    return SimpleNamespace(
        stopped=stopped,
        published=published,
        pub=SimpleNamespace(publish=published.append),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=Time)
        ),
        _maneuver_executor=SimpleNamespace(cancel=lambda: None),
        get_logger=lambda: SimpleNamespace(info=lambda message: None),
    )


class TestTrajGenStop(unittest.TestCase):
    def test_it_commands_until_it_is_told_to_stop(self):
        node = traj_gen()
        traj_gen_node.TrajGenNode.publish_command(
            node, Command((0.0, 1.0, 2.0), ZERO, 0.0, "tracking", 0.5)
        )
        self.assertEqual(len(node.published), 1)

    def test_a_stopped_traj_gen_leaves_the_topic_alone(self):
        node = traj_gen(stopped=True)
        traj_gen_node.TrajGenNode.publish_command(
            node, Command((0.0, 1.0, 2.0), ZERO, 0.0, "tracking", 0.5)
        )
        self.assertEqual(node.published, [])

    def test_the_service_stops_it_and_cancels_what_is_running(self):
        cancelled = []
        node = traj_gen()
        node._maneuver_executor = SimpleNamespace(
            cancel=lambda: cancelled.append(True)
        )
        response = traj_gen_node.TrajGenNode.on_stop(
            node, Trigger.Request(), Trigger.Response()
        )
        self.assertTrue(response.success)
        self.assertTrue(node.stopped)
        self.assertEqual(cancelled, [True])

    def test_the_service_starts_it_again(self):
        node = traj_gen(stopped=True)
        response = traj_gen_node.TrajGenNode.on_start(
            node, Trigger.Request(), Trigger.Response()
        )
        self.assertTrue(response.success)
        self.assertFalse(node.stopped)


class TestFlightManagerTakesOver(unittest.TestCase):
    """*** Regression: the drone dashed back to the takeoff pad. ***

    The manager's own goal is still the takeoff hold point while traj_gen flies
    the circuit, so taking the stream has to start from the vehicle.
    """

    def manager(self, state=None, hold=False):
        return SimpleNamespace(
            state=state or px4_flight_manager.HOLDING,
            hold_setpoint=hold,
            position=HERE,
            target=(-6.0, -2.25, -1.5),
            goal=(-6.0, -2.25, -1.5),
        )

    def take(self, node):
        return px4_flight_manager.PX4FlightManager.on_hold_stream(
            node, Trigger.Request(), Trigger.Response()
        )

    def release(self, node):
        return px4_flight_manager.PX4FlightManager.on_release_stream(
            node, Trigger.Request(), Trigger.Response()
        )

    def test_it_holds_where_the_drone_is(self):
        node = self.manager()
        response = self.take(node)
        self.assertTrue(response.success)
        self.assertTrue(node.hold_setpoint)
        self.assertEqual(node.target, (1.0, 2.0, -3.0))
        self.assertEqual(node.goal, node.target)

    def test_it_holds_the_heading_the_drone_is_flying(self):
        node = self.manager()
        node.target_yaw = 1.57
        self.take(node)
        self.assertAlmostEqual(node.target_yaw, 0.5)

    def test_it_refuses_on_the_ground(self):
        for state in (px4_flight_manager.IDLE, px4_flight_manager.LANDING):
            node = self.manager(state=state)
            response = self.take(node)
            self.assertFalse(response.success)
            self.assertFalse(node.hold_setpoint)
            self.assertEqual(node.target, (-6.0, -2.25, -1.5))

    def test_it_releases_the_stream_for_the_next_mission(self):
        node = self.manager(hold=True)
        response = self.release(node)
        self.assertTrue(response.success)
        self.assertFalse(node.hold_setpoint)
        self.assertIsNone(node.target)
        self.assertIsNone(node.goal)


if __name__ == "__main__":
    unittest.main(verbosity=2)
