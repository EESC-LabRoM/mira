#!/usr/bin/env python3
"""The gate that decides whether the tree may arm the drone.

`AVAILABLE_BACKENDS` is a safety interlock, not a feature flag: while
px4_flight_manager did not exist, selecting `px4` would have built a tree whose
ArmAndTakeoff called a service nobody served and sat RUNNING on the flight line
until its 90 s timeout. Now that the node exists the gate is open, so these
tests pin what each backend actually builds.
"""
import unittest

from imav_bt import interfaces
from imav_bt.behaviors import flight
from imav_bt.behaviors.services import CallService
from imav_bt.behaviors.stubs import Stub


class TestFlightBackend(unittest.TestCase):
    def test_the_default_is_the_stub(self):
        self.assertEqual(flight.flight_backend(None), flight.STUB)
        self.assertEqual(flight.flight_backend({}), flight.STUB)

    def test_the_stub_backend_builds_a_placeholder(self):
        leaf = flight.arm_and_takeoff({"flight_backend": "stub"})
        self.assertIsInstance(leaf, Stub)

    def test_the_px4_backend_calls_the_flight_manager(self):
        leaf = flight.arm_and_takeoff({"flight_backend": "px4"})
        self.assertIsInstance(leaf, CallService)
        self.assertEqual(leaf.service, interfaces.SRV_ARM_TAKEOFF)

    def test_px4_is_selectable_now_that_the_node_exists(self):
        self.assertIn(flight.PX4, flight.AVAILABLE_BACKENDS)
        self.assertEqual(flight.validate_flight_backend("PX4 "), flight.PX4)

    def test_an_unknown_backend_is_a_config_error_not_a_flight(self):
        with self.assertRaises(ValueError) as raised:
            flight.validate_flight_backend("mavros")
        self.assertIn("not a backend", str(raised.exception))


if __name__ == "__main__":
    unittest.main(verbosity=2)
