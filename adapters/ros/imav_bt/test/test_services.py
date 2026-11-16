#!/usr/bin/env python3
"""
test_services.py — CallService: the leaf that arms and lands the drone.

Everything the tree does through this leaf is consequential and irreversible on
the timescale of a tick, so the cases below are about what it does when the
answer is NOT a clean success:

  * The server is not up yet. Node start order is not the tree's to control, so
    this must be a bounded wait, not an instant refusal to arm.
  * The server never answers at all. Must convert to FAILURE on its own -- a
    leaf that waits forever is a drone that hovers until the battery dies.
  * The reply comes back success=false, or result() raises, or the future was
    cancelled. All FAILURE, and none of them may let an exception escape into
    the tick: that kills the tree, and with it the safety branch.
  * The leaf never blocks. bt_engine ticks from a timer on a single-threaded
    executor, so a leaf that waited on a future inside update() would stop the
    executor, stop the ticks, and freeze the safety branch -- while the thing on
    the other side is arming a drone.

Plus the root-level consequence of the last point: a failed emergency response
must not hand the tree back to the mission.

Runs with a fake client -- no rclpy.init(), no ROS graph.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import py_trees  # noqa: E402
from py_trees.common import Status  # noqa: E402

from imav_bt import blackboard as bb  # noqa: E402
from imav_bt.behaviors.services import CallService  # noqa: E402
from imav_bt.trees.root import build_root  # noqa: E402

SERVICE = "/px4_flight_manager/arm_takeoff"


class FakeResponse:
    def __init__(self, success=True, message=""):
        self.success = success
        self.message = message


class FakeFuture:
    """A future that completes only when the test says so."""

    def __init__(self):
        self._done = False
        self._result = None
        self._raises = None
        self.cancelled = False

    def done(self):
        return self._done

    def result(self):
        if self._raises is not None:
            raise self._raises
        return self._result

    def cancel(self):
        self.cancelled = True

    # -- test controls --
    def resolve(self, response):
        self._done, self._result = True, response

    def raise_on_result(self, exc):
        self._done, self._raises = True, exc


class FakeClient:
    def __init__(self, ready=True):
        self.ready = ready
        self.calls = []
        self.futures = []

    def wait_for_service(self, timeout_sec):
        return self.ready

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.calls.append(request)
        future = FakeFuture()
        self.futures.append(future)
        return future


class FakeLogger:
    def info(self, msg):
        pass

    def warn(self, msg):
        pass


class FakeNode:
    def __init__(self, client):
        self.client = client

    def create_client(self, srv_type, name):
        self.service_name = name
        return self.client

    def get_logger(self):
        return FakeLogger()


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t

    def advance(self, seconds):
        self.t += seconds


def make(client, clock, **kwargs):
    leaf = CallService(
        "ArmAndTakeoff", service=SERVICE, time_source=clock, **kwargs
    )
    leaf.setup(node=FakeNode(client))
    return leaf


class TestTheHappyPath(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.client = FakeClient()
        self.leaf = make(self.client, self.clock, timeout_s=60.0)

    def test_the_request_goes_out_once_and_the_leaf_waits(self):
        # Not once per tick: this is an arm command.
        for _ in range(5):
            self.assertEqual(self.leaf.tick_once() or self.leaf.status,
                             Status.RUNNING)
            self.clock.advance(0.1)
        self.assertEqual(len(self.client.calls), 1)

    def test_update_never_waits_on_the_future(self):
        # The executor completes futures BETWEEN ticks. If update() blocked on
        # one, it would stop the executor that has to complete it, and the
        # ticks, and the safety branch. So a pending future must return
        # immediately, which is what a never-completing future proves here.
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.RUNNING)
        self.assertFalse(self.client.futures[0].done())

    def test_success_true_is_success(self):
        self.leaf.tick_once()
        self.client.futures[0].resolve(FakeResponse(True, "armed"))
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.SUCCESS)
        self.assertEqual(self.leaf.feedback_message, "armed")

    def test_success_false_is_failure(self):
        self.leaf.tick_once()
        self.client.futures[0].resolve(FakeResponse(False, "not in offboard"))
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.FAILURE)


class TestDiscovery(unittest.TestCase):
    """A server that is not up YET is not the same as one that is not coming."""

    def setUp(self):
        self.clock = FakeClock()
        self.client = FakeClient(ready=False)

    def test_a_late_server_is_waited_for_not_failed(self):
        # The regression: this used to return FAILURE on the first tick, so an
        # ArmAndTakeoff lost a race with its own launch file and reported a
        # refusal to arm.
        leaf = make(self.client, self.clock, discovery_s=5.0)

        leaf.tick_once()
        self.assertEqual(leaf.status, Status.RUNNING)
        self.assertEqual(self.client.calls, [])

        self.clock.advance(2.0)
        self.client.ready = True
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.RUNNING)
        self.assertEqual(len(self.client.calls), 1, "should send once up")

        self.client.futures[0].resolve(FakeResponse(True))
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.SUCCESS)

    def test_a_server_that_never_appears_fails_when_the_budget_runs_out(self):
        leaf = make(self.client, self.clock, discovery_s=5.0)

        leaf.tick_once()
        self.clock.advance(4.9)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.RUNNING)

        self.clock.advance(0.2)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.FAILURE)
        self.assertIn("did not appear", leaf.feedback_message)

    def test_zero_discovery_fails_immediately(self):
        # What the unit suite wants: no waiting, no wall-clock in a test.
        leaf = make(self.client, self.clock, discovery_s=0.0)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.FAILURE)

    def test_the_discovery_budget_restarts_with_each_run_of_the_leaf(self):
        # Setup happens once, when the tree is built; the leaf may not run until
        # minutes later. Holding the setup-time verdict would fail a leaf over a
        # node that has been up the whole flight.
        leaf = make(self.client, self.clock, discovery_s=5.0)
        leaf.tick_once()
        self.clock.advance(10.0)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.FAILURE)

        self.client.ready = True
        leaf.tick_once()          # FAILURE terminated it; this is a fresh run
        self.assertEqual(leaf.status, Status.RUNNING)
        self.assertEqual(len(self.client.calls), 1)

    def test_no_client_at_all_fails_without_waiting(self):
        # Never given a ROS node. Waiting cannot fix that, so it is not a race.
        leaf = CallService("Land", service=SERVICE, discovery_s=30.0)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.FAILURE)


class TestTimeout(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.client = FakeClient()

    def test_a_server_that_never_answers_fails(self):
        leaf = make(self.client, self.clock, timeout_s=30.0)
        leaf.tick_once()
        self.clock.advance(29.0)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.RUNNING)

        self.clock.advance(2.0)
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.FAILURE)
        self.assertIn("did not answer", leaf.feedback_message)

    def test_the_reply_timeout_runs_from_the_send_not_from_initialise(self):
        # Otherwise time spent waiting for a late server would be charged to the
        # server's answer, and a slow-starting node would shorten the window the
        # climb is given.
        client = FakeClient(ready=False)
        leaf = make(client, self.clock, discovery_s=20.0, timeout_s=30.0)
        leaf.tick_once()

        self.clock.advance(15.0)
        client.ready = True
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.RUNNING)

        self.clock.advance(20.0)  # 35 s since initialise, 20 s since the send
        leaf.tick_once()
        self.assertEqual(leaf.status, Status.RUNNING)


class TestTheAnswerIsNotAnAnswer(unittest.TestCase):
    """Every way a future can complete without carrying a usable reply."""

    def setUp(self):
        self.clock = FakeClock()
        self.client = FakeClient()
        self.leaf = make(self.client, self.clock)

    def test_a_raising_future_is_failure_not_an_exception_in_the_tick(self):
        # An exception here propagates out of tick_once() and takes the tree
        # down -- including the safety branch.
        self.leaf.tick_once()
        self.client.futures[0].raise_on_result(RuntimeError("service died"))
        try:
            self.leaf.tick_once()
        except RuntimeError:
            self.fail("the exception escaped into the tick")
        self.assertEqual(self.leaf.status, Status.FAILURE)
        self.assertIn("raised", self.leaf.feedback_message)

    def test_a_none_response_is_failure(self):
        self.leaf.tick_once()
        self.client.futures[0].resolve(None)
        self.leaf.tick_once()
        self.assertEqual(self.leaf.status, Status.FAILURE)


class TestPreemption(unittest.TestCase):
    def test_terminate_cancels_a_pending_future(self):
        # The safety branch preempting a mission lands here. An abandoned future
        # would deliver its result into a leaf since re-initialised for a
        # different call -- a landing answering an arm.
        clock, client = FakeClock(), FakeClient()
        leaf = make(client, clock)
        leaf.tick_once()
        leaf.stop(Status.INVALID)
        self.assertTrue(client.futures[0].cancelled)

    def test_a_completed_future_is_not_cancelled(self):
        clock, client = FakeClock(), FakeClient()
        leaf = make(client, clock)
        leaf.tick_once()
        client.futures[0].resolve(FakeResponse(True))
        leaf.tick_once()
        self.assertFalse(client.futures[0].cancelled)


class TestAFailedEmergencyDoesNotResumeTheMission(unittest.TestCase):
    """The root-level consequence: SafetyOverride must latch on FAILURE.

    The root Selector takes the safety branch only while it returns SUCCESS or
    RUNNING. A responder that FAILS -- exactly what CallService does when the
    land service is down -- used to drop the tree straight back into the mission
    on the same tick, with the emergency still live.
    """

    def setUp(self):
        bb.reset()

    def _tripped_root(self, emergency_outcome):
        config = {
            "safety": {
                "require_odom": True,     # nothing publishes odom -> tripped
                "steps": {"EmergencyLand": {"outcome": emergency_outcome}},
            }
        }
        root = build_root(config, {})
        bb.client("test", write=["running", "flight_plan"]).running = True
        return root

    @staticmethod
    def _named(root, name):
        return next(b for b in root.iterate() if b.name == name)

    def test_a_failing_responder_keeps_the_branch_parked(self):
        root = self._tripped_root("failure")
        root.tick_once()

        self.assertEqual(bb.snapshot()["safety_reason"], "no odometry received")

        # INVALID, not FAILURE: a branch the Selector never reached. Checking
        # the status rather than the rendered tree matters -- unicode_tree
        # prints every node whether it ticked or not, so a string search here
        # passes either way and proves nothing.
        self.assertEqual(root.status, Status.RUNNING)
        self.assertEqual(self._named(root, "SafetyOverride").status,
                         Status.RUNNING)
        self.assertEqual(
            self._named(root, "FlightPlanRunner").status, Status.INVALID,
            "the mission ran while the emergency was still live",
        )

    def test_the_branch_is_still_released_when_there_is_no_emergency(self):
        # FailureIsRunning wraps the RESPONDER, not the Sequence: a FAILURE from
        # SafetyTripped means "no emergency" and must still fall through.
        root = build_root({"safety": {"require_odom": False}}, {})
        bb.client("test2", write=["running"]).running = True
        root.tick_once()
        self.assertEqual(self._named(root, "SafetyOverride").status,
                         Status.FAILURE)
        self.assertNotEqual(self._named(root, "FlightPlanRunner").status,
                            Status.INVALID)


if __name__ == "__main__":
    unittest.main(verbosity=2)
